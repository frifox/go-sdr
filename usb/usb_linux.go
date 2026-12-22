//go:build linux && (amd64 || arm64 || arm || 386 || riscv64 || loong64)

package usb

// Linux backend: raw usbfs ioctls on /dev/bus/usb/BBB/DDD, discovery via sysfs.
// No libusb, no cgo.

import (
	"context"
	"errors"
	"fmt"
	"os"
	"path/filepath"
	"strconv"
	"strings"
	"sync"
	"sync/atomic"
	"time"
	"unsafe"

	"golang.org/x/sys/unix"
)

const sysfsRoot = "/sys/bus/usb/devices"

// ioctl request encoding (asm-generic; valid for the architectures in the build tag).
const (
	iocNone  = 0
	iocWrite = 1
	iocRead  = 2
)

func ioc(dir, nr, size uintptr) uintptr {
	return dir<<30 | size<<16 | uintptr('U')<<8 | nr
}

// struct usbdevfs_ctrltransfer
type ctrlTransfer struct {
	RequestType uint8
	Request     uint8
	Value       uint16
	Index       uint16
	Length      uint16
	Timeout     uint32 // ms
	Data        unsafe.Pointer
}

// struct usbdevfs_urb (without the trailing iso packet descriptors)
type urb struct {
	Type            uint8
	Endpoint        uint8
	Status          int32
	Flags           uint32
	Buffer          unsafe.Pointer
	BufferLength    int32
	ActualLength    int32
	StartFrame      int32
	NumberOfPackets int32
	ErrorCount      int32
	Signr           uint32
	UserContext     unsafe.Pointer
}

// struct usbdevfs_getdriver
type getDriver struct {
	Interface uint32
	Driver    [256]byte
}

// struct usbdevfs_ioctl
type usbfsIoctl struct {
	Ifno int32
	Code int32
	Data unsafe.Pointer
}

const urbTypeBulk = 3

var (
	reqControl       = ioc(iocRead|iocWrite, 0, unsafe.Sizeof(ctrlTransfer{}))
	reqSetConfig     = ioc(iocRead, 5, 4)
	reqGetDriver     = ioc(iocWrite, 8, unsafe.Sizeof(getDriver{}))
	reqSubmitURB     = ioc(iocRead, 10, unsafe.Sizeof(urb{}))
	reqDiscardURB    = ioc(iocNone, 11, 0)
	reqReapURBNDelay = ioc(iocWrite, 13, unsafe.Sizeof(uintptr(0)))
	reqClaim         = ioc(iocRead, 15, 4)
	reqRelease       = ioc(iocRead, 16, 4)
	reqIoctl         = ioc(iocRead|iocWrite, 18, unsafe.Sizeof(usbfsIoctl{}))
	reqReset         = ioc(iocNone, 20, 0)
	reqDisconnect    = ioc(iocNone, 22, 0)
)

func ioctl(fd int, req uintptr, arg unsafe.Pointer) (int, error) {
	r, _, e := unix.Syscall(unix.SYS_IOCTL, uintptr(fd), req, uintptr(arg))
	if e != 0 {
		return 0, e
	}
	return int(r), nil
}

func mapErrno(op string, err error) error {
	var e unix.Errno
	if errors.As(err, &e) {
		switch e {
		case unix.ENODEV, unix.ESHUTDOWN, unix.ENOENT:
			return fmt.Errorf("%s: %w (%v)", op, ErrDisconnected, e)
		case unix.EBUSY:
			return fmt.Errorf("%s: %w", op, ErrBusy)
		case unix.ETIMEDOUT:
			return fmt.Errorf("%s: %w", op, ErrTimeout)
		}
	}
	return fmt.Errorf("%s: %w", op, err)
}

func readSysfs(dir, name string) string {
	b, err := os.ReadFile(filepath.Join(dir, name))
	if err != nil {
		return ""
	}
	return strings.TrimSpace(string(b))
}

func readSysfsUint(dir, name string, base int) (uint64, bool) {
	v, err := strconv.ParseUint(readSysfs(dir, name), base, 32)
	return v, err == nil
}

// List returns attached devices matching vid and (optionally) pids.
func List(vid uint16, pids ...uint16) ([]DeviceInfo, error) {
	entries, err := os.ReadDir(sysfsRoot)
	if err != nil {
		return nil, fmt.Errorf("usb: reading %s: %w", sysfsRoot, err)
	}
	var out []DeviceInfo
	for _, e := range entries {
		name := e.Name()
		if strings.Contains(name, ":") { // interface nodes like 1-1.2:1.0
			continue
		}
		dir := filepath.Join(sysfsRoot, name)
		v, ok1 := readSysfsUint(dir, "idVendor", 16)
		p, ok2 := readSysfsUint(dir, "idProduct", 16)
		if !ok1 || !ok2 || uint16(v) != vid || !matchPID(uint16(p), pids) {
			continue
		}
		bus, _ := readSysfsUint(dir, "busnum", 10)
		dev, _ := readSysfsUint(dir, "devnum", 10)
		rel, _ := readSysfsUint(dir, "bcdDevice", 16)
		out = append(out, DeviceInfo{
			VendorID:  uint16(v),
			ProductID: uint16(p),
			Product:   readSysfs(dir, "product"),
			Serial:    readSysfs(dir, "serial"),
			Release:   uint16(rel),
			Location:  fmt.Sprintf("bus %d addr %d (%s)", bus, dev, name),
			Port:      name,
			handle:    dir,
		})
	}
	return out, nil
}

// SerialPort returns the tty of a CDC-ACM (USB serial) device, e.g. /dev/ttyACM0.
func SerialPort(info DeviceInfo) (string, error) {
	// <device>/<device>:<config>.<interface>/tty/ttyACMn
	matches, _ := filepath.Glob(filepath.Join(info.handle, filepath.Base(info.handle)+":*", "tty", "tty*"))
	if len(matches) == 0 {
		return "", fmt.Errorf("usb: %s has no serial port (is the cdc_acm driver loaded?)", info.Location)
	}
	return "/dev/" + filepath.Base(matches[0]), nil
}

type linuxDevice struct {
	info DeviceInfo
	fd   int

	mu      sync.Mutex // serialises control transfers and close
	ctrlBuf []byte
	closed  bool

	streaming atomic.Bool
}

// openMu makes looking at which driver holds the interface, detaching it and
// claiming the interface one step. Without it two goroutines opening the same
// device at once could both see the kernel's driver there, and the second
// one's detach would then remove the first one's claim instead: both ended
// up talking to one dongle.
var openMu sync.Mutex

// Open opens the device and claims interface 0, detaching a kernel driver if one is bound.
func Open(info DeviceInfo) (Device, error) {
	openMu.Lock()
	defer openMu.Unlock()
	bus, ok1 := readSysfsUint(info.handle, "busnum", 10)
	dev, ok2 := readSysfsUint(info.handle, "devnum", 10)
	if !ok1 || !ok2 {
		return nil, fmt.Errorf("usb: open %s: %w", info.Location, ErrDisconnected)
	}
	path := fmt.Sprintf("/dev/bus/usb/%03d/%03d", bus, dev)
	fd, err := unix.Open(path, unix.O_RDWR|unix.O_CLOEXEC, 0)
	if err != nil {
		if errors.Is(err, unix.EACCES) || errors.Is(err, unix.EPERM) {
			return nil, fmt.Errorf("usb: open %s: %w (run as root or add a udev rule granting access)", path, err)
		}
		return nil, mapErrno("usb: open "+path, err)
	}
	d := &linuxDevice{info: info, fd: fd, ctrlBuf: make([]byte, 4096)}

	// The kernel may ship a "hackrf" (or other) driver that binds the interface.
	gd := getDriver{Interface: 0}
	if _, err := ioctl(fd, reqGetDriver, unsafe.Pointer(&gd)); err == nil {
		name := string(gd.Driver[:clen(gd.Driver[:])])
		if name != "usbfs" {
			cmd := usbfsIoctl{Ifno: 0, Code: int32(reqDisconnect)}
			if _, err := ioctl(fd, reqIoctl, unsafe.Pointer(&cmd)); err != nil {
				unix.Close(fd)
				return nil, mapErrno("usb: detach kernel driver "+name, err)
			}
		}
	}

	if cfg, ok := readSysfsUint(info.handle, "bConfigurationValue", 10); !ok || cfg != 1 {
		one := uint32(1)
		if _, err := ioctl(fd, reqSetConfig, unsafe.Pointer(&one)); err != nil {
			unix.Close(fd)
			return nil, mapErrno("usb: set configuration", err)
		}
	}

	ifnum := uint32(0)
	if _, err := ioctl(fd, reqClaim, unsafe.Pointer(&ifnum)); err != nil {
		unix.Close(fd)
		return nil, mapErrno("usb: claim interface", err)
	}
	return d, nil
}

func clen(b []byte) int {
	for i, c := range b {
		if c == 0 {
			return i
		}
	}
	return len(b)
}

func (d *linuxDevice) Info() DeviceInfo { return d.info }

func (d *linuxDevice) Control(reqType, request uint8, value, index uint16, data []byte, timeout time.Duration) (int, error) {
	d.mu.Lock()
	defer d.mu.Unlock()
	if d.closed {
		return 0, ErrDisconnected
	}
	if len(data) > len(d.ctrlBuf) {
		d.ctrlBuf = make([]byte, len(data))
	}
	in := reqType&0x80 != 0
	if !in {
		copy(d.ctrlBuf, data)
	}
	ct := ctrlTransfer{
		RequestType: reqType,
		Request:     request,
		Value:       value,
		Index:       index,
		Length:      uint16(len(data)),
		Timeout:     uint32(timeout / time.Millisecond),
		Data:        unsafe.Pointer(&d.ctrlBuf[0]),
	}
	n, err := ioctl(d.fd, reqControl, unsafe.Pointer(&ct))
	if err != nil {
		return 0, mapErrno("usb: control", err)
	}
	if in {
		copy(data, d.ctrlBuf[:n])
	}
	return n, nil
}

func (d *linuxDevice) ReadStream(ctx context.Context, ep uint8, bufSize, numBufs int, stall time.Duration, fn func([]byte)) error {
	if !d.streaming.CompareAndSwap(false, true) {
		return errors.New("usb: stream already running")
	}
	defer d.streaming.Store(false)

	// Transfer buffers live outside the Go heap so the kernel can hold their
	// addresses for as long as it likes.
	mem, err := unix.Mmap(-1, 0, bufSize*numBufs, unix.PROT_READ|unix.PROT_WRITE, unix.MAP_ANON|unix.MAP_PRIVATE)
	if err != nil {
		return fmt.Errorf("usb: mmap stream buffers: %w", err)
	}
	urbs := make([]urb, numBufs) // heap allocated; Go's heap does not move objects
	inflight := make([]bool, numBufs)
	nInflight := 0

	submit := func(i int) error {
		u := &urbs[i]
		*u = urb{
			Type:         urbTypeBulk,
			Endpoint:     ep,
			Buffer:       unsafe.Pointer(&mem[i*bufSize]),
			BufferLength: int32(bufSize),
		}
		if _, err := ioctl(d.fd, reqSubmitURB, unsafe.Pointer(u)); err != nil {
			return mapErrno("usb: submit urb", err)
		}
		inflight[i] = true
		nInflight++
		return nil
	}
	// reap returns the index of a completed URB, or -1 if none is ready.
	reap := func() (int, error) {
		var p *urb
		if _, err := ioctl(d.fd, reqReapURBNDelay, unsafe.Pointer(&p)); err != nil {
			if errors.Is(err, unix.EAGAIN) {
				return -1, nil
			}
			return -1, mapErrno("usb: reap urb", err)
		}
		for i := range urbs {
			if p == &urbs[i] {
				if inflight[i] {
					inflight[i] = false
					nInflight--
				}
				return i, nil
			}
		}
		return -1, nil // not ours; ignore
	}
	defer func() {
		// Cancel whatever is still queued and collect it, so the kernel holds
		// no references into mem when it is unmapped.
		for i := range urbs {
			if inflight[i] {
				ioctl(d.fd, reqDiscardURB, unsafe.Pointer(&urbs[i]))
			}
		}
		deadline := time.Now().Add(500 * time.Millisecond)
		for nInflight > 0 && time.Now().Before(deadline) {
			pfd := []unix.PollFd{{Fd: int32(d.fd), Events: unix.POLLOUT}}
			unix.Poll(pfd, 50)
			if _, err := reap(); err != nil {
				break // device gone: closing the fd frees the URBs
			}
		}
		if nInflight == 0 {
			unix.Munmap(mem)
		}
		// else: leak the mapping rather than risk the kernel writing into reused memory.
	}()

	for i := 0; i < numBufs; i++ {
		if err := submit(i); err != nil {
			return err
		}
	}

	lastData := time.Now()
	for {
		if err := ctx.Err(); err != nil {
			return err
		}
		pfd := []unix.PollFd{{Fd: int32(d.fd), Events: unix.POLLOUT}}
		n, err := unix.Poll(pfd, 100)
		if err != nil && !errors.Is(err, unix.EINTR) {
			return fmt.Errorf("usb: poll: %w", err)
		}
		got := false
		if n > 0 {
			for {
				i, err := reap()
				if err != nil {
					return err
				}
				if i < 0 {
					break
				}
				got = true
				u := &urbs[i]
				if u.Status != 0 {
					return urbStatusError(u.Status)
				}
				if u.ActualLength > 0 {
					off := i * bufSize
					fn(mem[off : off+int(u.ActualLength)])
					lastData = time.Now()
				}
				if err := submit(i); err != nil {
					return err
				}
			}
			if !got && pfd[0].Revents&(unix.POLLERR|unix.POLLHUP|unix.POLLNVAL) != 0 {
				return fmt.Errorf("usb: stream: %w", ErrDisconnected)
			}
		}
		if time.Since(lastData) > stall {
			return ErrStall
		}
	}
}

func urbStatusError(status int32) error {
	e := unix.Errno(-status)
	switch e {
	case unix.ENODEV, unix.ESHUTDOWN, unix.ENOENT, unix.ECONNRESET:
		return fmt.Errorf("usb: transfer failed: %w (%v)", ErrDisconnected, e)
	}
	return fmt.Errorf("usb: transfer failed: %v", e)
}

func (d *linuxDevice) Reset() error {
	d.mu.Lock()
	defer d.mu.Unlock()
	if d.closed {
		return ErrDisconnected
	}
	if _, err := ioctl(d.fd, reqReset, nil); err != nil {
		return mapErrno("usb: reset", err)
	}
	return nil
}

func (d *linuxDevice) Close() error {
	d.mu.Lock()
	defer d.mu.Unlock()
	if d.closed {
		return nil
	}
	d.closed = true
	ifnum := uint32(0)
	ioctl(d.fd, reqRelease, unsafe.Pointer(&ifnum))
	return unix.Close(d.fd)
}
