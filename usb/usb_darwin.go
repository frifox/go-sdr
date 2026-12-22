//go:build darwin

package usb

// macOS backend: IOKit's IOUSBLib, reached through purego (dlopen + direct
// calls), so the binary still builds with CGO_ENABLED=0.

import (
	"context"
	"errors"
	"fmt"
	"os"
	"runtime"
	"strconv"
	"sync"
	"sync/atomic"
	"syscall"
	"time"
	"unsafe"

	"github.com/ebitengine/purego"
)

// IOReturn codes we care about.
const (
	kIOReturnSuccess         = 0
	kIOReturnNoDevice        = 0xe00002c0
	kIOReturnExclusiveAccess = 0xe00002c5
	kIOReturnNotOpen         = 0xe00002cd
	kIOReturnAborted         = 0xe00002eb
	kIOReturnNotResponding   = 0xe00002ed
	kIOUSBPipeStalled        = 0xe000404f
	kIOUSBTransactionTimeout = 0xe0004051

	kCFStringEncodingUTF8 = 0x08000100
	kCFNumberSInt32Type   = 3
)

// CFUUIDs from IOUSBLib.h / IOCFPlugIn.h.
const (
	uuidDeviceUserClient    = "9DC7B780-9EC0-11D4-A54F-000A27052861"
	uuidInterfaceUserClient = "2D9786C6-9EF3-11D4-AD51-000A27052861"
	uuidCFPlugInInterface   = "C244E858-109C-11D4-91D4-0050E4C6426F"
)

var (
	// kIOUSBDeviceInterfaceID182 / kIOUSBInterfaceInterfaceID182, as raw CFUUIDBytes.
	iidDevice182    = [16]byte{0x15, 0x2f, 0xc4, 0x96, 0x48, 0x91, 0x11, 0xD5, 0x9d, 0x52, 0x00, 0x0a, 0x27, 0x80, 0x1e, 0x86}
	iidInterface182 = [16]byte{0x49, 0x23, 0xac, 0x4c, 0x48, 0x96, 0x11, 0xD5, 0x92, 0x08, 0x00, 0x0a, 0x27, 0x80, 0x1e, 0x86}
)

// COM-style vtable slots (slot 0 is _reserved, 1..3 are IUnknown), counted
// from the struct definitions in IOUSBLib.h.
const (
	slotQueryInterface = 1
	slotRelease        = 3

	// IOUSBDeviceInterface182
	devCreateAsyncEventSource  = 4
	devUSBDeviceOpen           = 8
	devUSBDeviceClose          = 9
	devGetConfiguration        = 22
	devSetConfiguration        = 23
	devResetDevice             = 25
	devCreateInterfaceIterator = 28
	devDeviceRequestTO         = 30
	devDeviceRequestAsyncTO    = 31
	devAbortPipeZero           = 33

	// IOUSBInterfaceInterface182
	intfCreateAsyncEventSource = 4
	intfUSBInterfaceOpen       = 8
	intfUSBInterfaceClose      = 9
	intfGetNumEndpoints        = 19
	intfGetPipeProperties      = 26
	intfAbortPipe              = 28
	intfReadPipeAsync          = 33

	kIOUSBFindInterfaceDontCare = 0xFFFF
)

// IOUSBDevRequestTO (natural alignment, 32 bytes).
type devRequestTO struct {
	RequestType       uint8
	Request           uint8
	Value             uint16
	Index             uint16
	Length            uint16
	Data              unsafe.Pointer
	LenDone           uint32
	NoDataTimeout     uint32
	CompletionTimeout uint32
}

type findInterfaceRequest struct {
	Class, SubClass, Protocol, AltSetting uint16
}

var (
	loadOnce sync.Once
	loadErr  error

	ioServiceMatching                 func(name string) uintptr
	ioServiceGetMatchingServices      func(mainPort uint32, matching uintptr, iter *uint32) int32
	ioIteratorNext                    func(iter uint32) uint32
	ioObjectRelease                   func(obj uint32) int32
	ioRegistryEntryCreateCFProperty   func(entry uint32, key uintptr, allocator uintptr, options uint32) uintptr
	ioRegistryEntryGetRegistryEntryID func(entry uint32, id *uint64) int32
	ioCreatePlugInInterfaceForService func(service uint32, pluginType, interfaceType uintptr, iface *uintptr, score *int32) int32
	ioDestroyPlugInInterface          func(iface uintptr) int32
	ioRegistryEntrySearchCFProperty   func(entry uint32, plane string, key uintptr, allocator uintptr, options uint32) uintptr

	cfStringCreateWithCString func(alloc uintptr, s string, encoding uint32) uintptr
	cfStringGetCString        func(str uintptr, buf *byte, size int, encoding uint32) bool
	cfNumberGetValue          func(num uintptr, typ int, out *int32) bool
	cfGetTypeID               func(obj uintptr) uintptr
	cfStringGetTypeID         func() uintptr
	cfNumberGetTypeID         func() uintptr
	cfRelease                 func(obj uintptr)
	cfUUIDCreateFromString    func(alloc uintptr, str uintptr) uintptr
	cfRunLoopGetCurrent       func() uintptr
	cfRunLoopAddSource        func(rl, source, mode uintptr)
	cfRunLoopRemoveSource     func(rl, source, mode uintptr)
	cfRunLoopRunInMode        func(mode uintptr, seconds float64, returnAfterSourceHandled bool) int32

	runLoopDefaultMode uintptr
	cfUUIDDeviceClient uintptr
	cfUUIDIntfClient   uintptr
	cfUUIDPlugIn       uintptr
	readCallback       uintptr
)

func load() error {
	loadOnce.Do(func() {
		iokit, err := purego.Dlopen("/System/Library/Frameworks/IOKit.framework/IOKit", purego.RTLD_LAZY|purego.RTLD_GLOBAL)
		if err != nil {
			loadErr = fmt.Errorf("usb: load IOKit: %w", err)
			return
		}
		cf, err := purego.Dlopen("/System/Library/Frameworks/CoreFoundation.framework/CoreFoundation", purego.RTLD_LAZY|purego.RTLD_GLOBAL)
		if err != nil {
			loadErr = fmt.Errorf("usb: load CoreFoundation: %w", err)
			return
		}
		purego.RegisterLibFunc(&ioServiceMatching, iokit, "IOServiceMatching")
		purego.RegisterLibFunc(&ioServiceGetMatchingServices, iokit, "IOServiceGetMatchingServices")
		purego.RegisterLibFunc(&ioIteratorNext, iokit, "IOIteratorNext")
		purego.RegisterLibFunc(&ioObjectRelease, iokit, "IOObjectRelease")
		purego.RegisterLibFunc(&ioRegistryEntryCreateCFProperty, iokit, "IORegistryEntryCreateCFProperty")
		purego.RegisterLibFunc(&ioRegistryEntryGetRegistryEntryID, iokit, "IORegistryEntryGetRegistryEntryID")
		purego.RegisterLibFunc(&ioCreatePlugInInterfaceForService, iokit, "IOCreatePlugInInterfaceForService")
		purego.RegisterLibFunc(&ioDestroyPlugInInterface, iokit, "IODestroyPlugInInterface")
		purego.RegisterLibFunc(&ioRegistryEntrySearchCFProperty, iokit, "IORegistryEntrySearchCFProperty")

		purego.RegisterLibFunc(&cfStringCreateWithCString, cf, "CFStringCreateWithCString")
		purego.RegisterLibFunc(&cfStringGetCString, cf, "CFStringGetCString")
		purego.RegisterLibFunc(&cfNumberGetValue, cf, "CFNumberGetValue")
		purego.RegisterLibFunc(&cfGetTypeID, cf, "CFGetTypeID")
		purego.RegisterLibFunc(&cfStringGetTypeID, cf, "CFStringGetTypeID")
		purego.RegisterLibFunc(&cfNumberGetTypeID, cf, "CFNumberGetTypeID")
		purego.RegisterLibFunc(&cfRelease, cf, "CFRelease")
		purego.RegisterLibFunc(&cfUUIDCreateFromString, cf, "CFUUIDCreateFromString")
		purego.RegisterLibFunc(&cfRunLoopGetCurrent, cf, "CFRunLoopGetCurrent")
		purego.RegisterLibFunc(&cfRunLoopAddSource, cf, "CFRunLoopAddSource")
		purego.RegisterLibFunc(&cfRunLoopRemoveSource, cf, "CFRunLoopRemoveSource")
		purego.RegisterLibFunc(&cfRunLoopRunInMode, cf, "CFRunLoopRunInMode")

		modeSym, err := purego.Dlsym(cf, "kCFRunLoopDefaultMode")
		if err != nil {
			loadErr = fmt.Errorf("usb: kCFRunLoopDefaultMode: %w", err)
			return
		}
		runLoopDefaultMode = deref(modeSym)

		cfUUIDDeviceClient = makeUUID(uuidDeviceUserClient)
		cfUUIDIntfClient = makeUUID(uuidInterfaceUserClient)
		cfUUIDPlugIn = makeUUID(uuidCFPlugInInterface)

		readCallback = purego.NewCallback(readPipeCallback)
		controlCallback = purego.NewCallback(controlDone)
	})
	return loadErr
}

func makeUUID(s string) uintptr {
	str := cfStringCreateWithCString(0, s, kCFStringEncodingUTF8)
	defer cfRelease(str)
	return cfUUIDCreateFromString(0, str)
}

func ioErr(op string, ret uint32) error {
	switch ret {
	case kIOReturnNoDevice, kIOReturnNotResponding, kIOReturnAborted, kIOReturnNotOpen:
		return fmt.Errorf("%s: %w (IOReturn 0x%08x)", op, ErrDisconnected, ret)
	case kIOReturnExclusiveAccess:
		return fmt.Errorf("%s: %w", op, ErrBusy)
	case kIOUSBTransactionTimeout:
		return fmt.Errorf("%s: %w (IOReturn 0x%08x)", op, ErrTimeout, ret)
	}
	return fmt.Errorf("%s: IOReturn 0x%08x", op, ret)
}

// deref reads a pointer-sized word from memory owned by the system (not the
// Go heap), written so that the address never exists as a Go pointer value.
func deref(addr uintptr) uintptr {
	return **(**uintptr)(unsafe.Pointer(&addr))
}

// vtableFn returns the function pointer in the given vtable slot of a COM-style object.
func vtableFn(obj uintptr, slot int) uintptr {
	return deref(deref(obj) + uintptr(slot)*unsafe.Sizeof(uintptr(0)))
}

// queryInterface calls IUnknown::QueryInterface; the CFUUIDBytes argument is a
// 16-byte struct passed by value, i.e. in two integer registers.
func queryInterface(obj uintptr, iid [16]byte) (uintptr, error) {
	var qi func(self uintptr, lo, hi uint64, out *uintptr) int32
	purego.RegisterFunc(&qi, vtableFn(obj, slotQueryInterface))
	lo := *(*uint64)(unsafe.Pointer(&iid[0]))
	hi := *(*uint64)(unsafe.Pointer(&iid[8]))
	var out uintptr
	if hr := qi(obj, lo, hi, &out); hr != 0 || out == 0 {
		return 0, fmt.Errorf("usb: QueryInterface failed (HRESULT 0x%08x)", uint32(hr))
	}
	return out, nil
}

func release(obj uintptr) {
	var rel func(self uintptr) uint32
	purego.RegisterFunc(&rel, vtableFn(obj, slotRelease))
	rel(obj)
}

func propString(entry uint32, key string) string {
	k := cfStringCreateWithCString(0, key, kCFStringEncodingUTF8)
	defer cfRelease(k)
	return cfString(ioRegistryEntryCreateCFProperty(entry, k, 0, 0))
}

// cfString converts and releases a CFString (or returns "" for anything else).
func cfString(v uintptr) string {
	if v == 0 {
		return ""
	}
	defer cfRelease(v)
	if cfGetTypeID(v) != cfStringGetTypeID() {
		return ""
	}
	buf := make([]byte, 256)
	if !cfStringGetCString(v, &buf[0], len(buf), kCFStringEncodingUTF8) {
		return ""
	}
	for i, c := range buf {
		if c == 0 {
			return string(buf[:i])
		}
	}
	return string(buf)
}

func propInt(entry uint32, key string) (int32, bool) {
	k := cfStringCreateWithCString(0, key, kCFStringEncodingUTF8)
	defer cfRelease(k)
	v := ioRegistryEntryCreateCFProperty(entry, k, 0, 0)
	if v == 0 {
		return 0, false
	}
	defer cfRelease(v)
	if cfGetTypeID(v) != cfNumberGetTypeID() {
		return 0, false
	}
	var n int32
	if !cfNumberGetValue(v, kCFNumberSInt32Type, &n) {
		return 0, false
	}
	return n, true
}

// eachDevice calls fn for every USB device service; fn returns true to stop
// and keep the service (the caller then owns that reference).
func eachDevice(fn func(service uint32) bool) error {
	for _, class := range []string{"IOUSBHostDevice", "IOUSBDevice"} {
		matching := ioServiceMatching(class)
		if matching == 0 {
			continue
		}
		var iter uint32
		if kr := ioServiceGetMatchingServices(0, matching, &iter); kr != 0 { // consumes matching
			return fmt.Errorf("usb: IOServiceGetMatchingServices: 0x%08x", uint32(kr))
		}
		found := false
		for {
			svc := ioIteratorNext(iter)
			if svc == 0 {
				break
			}
			found = true
			if fn(svc) {
				ioObjectRelease(iter)
				return nil
			}
			ioObjectRelease(svc)
		}
		ioObjectRelease(iter)
		if found {
			return nil
		}
	}
	return nil
}

func serviceInfo(svc uint32) (DeviceInfo, bool) {
	v, ok1 := propInt(svc, "idVendor")
	p, ok2 := propInt(svc, "idProduct")
	if !ok1 || !ok2 {
		return DeviceInfo{}, false
	}
	var id uint64
	ioRegistryEntryGetRegistryEntryID(svc, &id)
	loc, _ := propInt(svc, "locationID")
	rel, _ := propInt(svc, "bcdDevice")
	serial := propString(svc, "USB Serial Number")
	if serial == "" {
		serial = propString(svc, "kUSBSerialNumberString")
	}
	return DeviceInfo{
		VendorID:  uint16(v),
		ProductID: uint16(p),
		Product:   propString(svc, "USB Product Name"),
		Serial:    serial,
		Release:   uint16(rel),
		Location:  fmt.Sprintf("location 0x%08x", uint32(loc)),
		handle:    strconv.FormatUint(id, 10),
	}, true
}

// List returns attached devices matching vid and (optionally) pids.
func List(vid uint16, pids ...uint16) ([]DeviceInfo, error) {
	if err := load(); err != nil {
		return nil, err
	}
	var out []DeviceInfo
	err := eachDevice(func(svc uint32) bool {
		if info, ok := serviceInfo(svc); ok && info.VendorID == vid && matchPID(info.ProductID, pids) {
			out = append(out, info)
		}
		return false
	})
	return out, err
}

// findService returns the registry entry of a listed device (caller releases), or 0.
func findService(info DeviceInfo) (uint32, error) {
	var svc uint32
	err := eachDevice(func(s uint32) bool {
		if i, ok := serviceInfo(s); ok && i.handle == info.handle {
			svc = s
			return true
		}
		return false
	})
	return svc, err
}

// SerialPort returns the tty of a CDC-ACM (USB serial) device, e.g. /dev/cu.usbmodem1.
func SerialPort(info DeviceInfo) (string, error) {
	if err := load(); err != nil {
		return "", err
	}
	svc, err := findService(info)
	if err != nil {
		return "", err
	}
	if svc == 0 {
		return "", fmt.Errorf("usb: %s: %w", info.Location, ErrDisconnected)
	}
	defer ioObjectRelease(svc)
	k := cfStringCreateWithCString(0, "IOCalloutDevice", kCFStringEncodingUTF8)
	defer cfRelease(k)
	const kIORegistryIterateRecursively = 1
	path := cfString(ioRegistryEntrySearchCFProperty(svc, "IOService", k, 0, kIORegistryIterateRecursively))
	if path == "" {
		return "", fmt.Errorf("usb: %s has no serial port", info.Location)
	}
	return path, nil
}

type darwinDevice struct {
	info DeviceInfo
	dev  uintptr // IOUSBDeviceInterface182**
	intf uintptr // IOUSBInterfaceInterface182**
	src  uintptr // CFRunLoopSourceRef for async completions on the interface (streaming)
	csrc uintptr // CFRunLoopSourceRef for async completions on the device (control requests)

	pipes map[uint8]uint8 // endpoint address -> pipeRef

	// typed entry points into the two vtables
	deviceRequestAsyncTO func(self uintptr, req *devRequestTO, callback, refcon uintptr) uint32
	abortPipeZero        func(self uintptr) uint32
	resetDevice          func(self uintptr) uint32
	deviceClose          func(self uintptr) uint32
	interfaceClose       func(self uintptr) uint32
	abortPipe            func(self uintptr, pipeRef uint8) uint32
	readPipeAsync        func(self uintptr, pipeRef uint8, buf uintptr, size uint32, callback uintptr, refcon uintptr) uint32

	mu      sync.Mutex // serialises control transfers and close
	req     devRequestTO
	ctrlBuf []byte // outside the Go heap: the kernel holds its address during a request
	closed  bool

	streaming atomic.Bool
}

// Open opens the device and its interface 0.
func Open(info DeviceInfo) (Device, error) {
	if err := load(); err != nil {
		return nil, err
	}
	svc, err := findService(info)
	if err != nil {
		return nil, err
	}
	if svc == 0 {
		return nil, fmt.Errorf("usb: open %s: %w", info.Location, ErrDisconnected)
	}
	defer ioObjectRelease(svc)

	d := &darwinDevice{info: info, pipes: map[uint8]uint8{}, ctrlBuf: make([]byte, 4096)}
	ok := false
	defer func() {
		if !ok {
			d.Close()
		}
	}()

	plugin, err := createPlugIn(svc, cfUUIDDeviceClient)
	if err != nil {
		return nil, fmt.Errorf("usb: open device: %w", err)
	}
	d.dev, err = queryInterface(plugin, iidDevice182)
	ioDestroyPlugInInterface(plugin)
	if err != nil {
		return nil, err
	}

	var devOpen func(self uintptr) uint32
	var getConfig func(self uintptr, cfg *uint8) uint32
	var setConfig func(self uintptr, cfg uint8) uint32
	var createIntfIter func(self uintptr, req *findInterfaceRequest, iter *uint32) uint32
	purego.RegisterFunc(&devOpen, vtableFn(d.dev, devUSBDeviceOpen))
	purego.RegisterFunc(&getConfig, vtableFn(d.dev, devGetConfiguration))
	purego.RegisterFunc(&setConfig, vtableFn(d.dev, devSetConfiguration))
	purego.RegisterFunc(&createIntfIter, vtableFn(d.dev, devCreateInterfaceIterator))
	var createDevSource func(self uintptr, source *uintptr) uint32
	purego.RegisterFunc(&createDevSource, vtableFn(d.dev, devCreateAsyncEventSource))
	purego.RegisterFunc(&d.deviceRequestAsyncTO, vtableFn(d.dev, devDeviceRequestAsyncTO))
	purego.RegisterFunc(&d.abortPipeZero, vtableFn(d.dev, devAbortPipeZero))
	purego.RegisterFunc(&d.resetDevice, vtableFn(d.dev, devResetDevice))

	if ret := devOpen(d.dev); ret != kIOReturnSuccess {
		return nil, ioErr("usb: USBDeviceOpen", ret)
	}
	// Only now is USBDeviceClose valid.
	purego.RegisterFunc(&d.deviceClose, vtableFn(d.dev, devUSBDeviceClose))
	if ret := createDevSource(d.dev, &d.csrc); ret != kIOReturnSuccess {
		return nil, ioErr("usb: CreateDeviceAsyncEventSource", ret)
	}
	if d.ctrlBuf, err = syscall.Mmap(-1, 0, ctrlBufSize, syscall.PROT_READ|syscall.PROT_WRITE, syscall.MAP_ANON|syscall.MAP_PRIVATE); err != nil {
		return nil, fmt.Errorf("usb: control buffer: %w", err)
	}

	var cfg uint8
	if ret := getConfig(d.dev, &cfg); ret != kIOReturnSuccess || cfg != 1 {
		if ret := setConfig(d.dev, 1); ret != kIOReturnSuccess {
			return nil, ioErr("usb: SetConfiguration", ret)
		}
	}

	// The interface nub can take a moment to appear after configuration.
	var intfSvc uint32
	for attempt := 0; attempt < 20 && intfSvc == 0; attempt++ {
		if attempt > 0 {
			time.Sleep(50 * time.Millisecond)
		}
		req := findInterfaceRequest{kIOUSBFindInterfaceDontCare, kIOUSBFindInterfaceDontCare, kIOUSBFindInterfaceDontCare, kIOUSBFindInterfaceDontCare}
		var iter uint32
		if ret := createIntfIter(d.dev, &req, &iter); ret != kIOReturnSuccess {
			return nil, ioErr("usb: CreateInterfaceIterator", ret)
		}
		intfSvc = ioIteratorNext(iter) // HackRF exposes a single interface (0)
		ioObjectRelease(iter)
	}
	if intfSvc == 0 {
		return nil, errors.New("usb: device has no interface")
	}
	defer ioObjectRelease(intfSvc)

	plugin, err = createPlugIn(intfSvc, cfUUIDIntfClient)
	if err != nil {
		return nil, fmt.Errorf("usb: open interface: %w", err)
	}
	d.intf, err = queryInterface(plugin, iidInterface182)
	ioDestroyPlugInInterface(plugin)
	if err != nil {
		return nil, err
	}

	var intfOpen func(self uintptr) uint32
	var numEndpoints func(self uintptr, n *uint8) uint32
	var pipeProps func(self uintptr, pipeRef uint8, direction, number, transferType *uint8, maxPacket *uint16, interval *uint8) uint32
	var createSource func(self uintptr, source *uintptr) uint32
	purego.RegisterFunc(&intfOpen, vtableFn(d.intf, intfUSBInterfaceOpen))
	purego.RegisterFunc(&numEndpoints, vtableFn(d.intf, intfGetNumEndpoints))
	purego.RegisterFunc(&pipeProps, vtableFn(d.intf, intfGetPipeProperties))
	purego.RegisterFunc(&createSource, vtableFn(d.intf, intfCreateAsyncEventSource))
	purego.RegisterFunc(&d.abortPipe, vtableFn(d.intf, intfAbortPipe))
	purego.RegisterFunc(&d.readPipeAsync, vtableFn(d.intf, intfReadPipeAsync))

	if ret := intfOpen(d.intf); ret != kIOReturnSuccess {
		return nil, ioErr("usb: USBInterfaceOpen", ret)
	}
	purego.RegisterFunc(&d.interfaceClose, vtableFn(d.intf, intfUSBInterfaceClose))

	var n uint8
	if ret := numEndpoints(d.intf, &n); ret != kIOReturnSuccess {
		return nil, ioErr("usb: GetNumEndpoints", ret)
	}
	for ref := uint8(1); ref <= n; ref++ {
		var dir, num, typ, interval uint8
		var mps uint16
		if ret := pipeProps(d.intf, ref, &dir, &num, &typ, &mps, &interval); ret != kIOReturnSuccess {
			continue
		}
		addr := num
		if dir == 1 { // kUSBIn
			addr |= 0x80
		}
		d.pipes[addr] = ref
	}

	if ret := createSource(d.intf, &d.src); ret != kIOReturnSuccess {
		return nil, ioErr("usb: CreateInterfaceAsyncEventSource", ret)
	}
	ok = true
	return d, nil
}

func createPlugIn(svc uint32, clientType uintptr) (uintptr, error) {
	var plugin uintptr
	var score int32
	var kr int32
	// Right after hot-plug the user client may not be ready yet.
	for attempt := 0; attempt < 10; attempt++ {
		kr = ioCreatePlugInInterfaceForService(svc, clientType, cfUUIDPlugIn, &plugin, &score)
		if kr == 0 && plugin != 0 {
			return plugin, nil
		}
		time.Sleep(50 * time.Millisecond)
	}
	return 0, fmt.Errorf("IOCreatePlugInInterfaceForService: 0x%08x", uint32(kr))
}

func (d *darwinDevice) Info() DeviceInfo { return d.info }

// ctrlBufSize bounds the data stage of a control request.
const ctrlBufSize = 16384

// Control requests are issued with the asynchronous call and completed
// through a run loop, the way libusb does it, and not with the synchronous
// DeviceRequestTO. The synchronous call comes back as kIOReturnAborted now
// and then for no visible reason (about one request in 80 while the Go
// runtime is busy, far fewer in a quiet process), after the request has
// started. A HackRF shrugs that off, but an RTL2832U whose control transfer
// is cut short stops answering control requests for good, until its power is
// cycled. Through the asynchronous call, 16000 requests under the same load
// all completed.
type controlResult struct {
	done   bool
	result uint32
	n      int
}

var (
	controlMu       sync.Mutex
	controlPending  = map[uintptr]*controlResult{}
	controlNextID   uintptr
	controlCallback uintptr // IOAsyncCallback1, created in load
)

// controlDone is IOAsyncCallback1. It runs inside CFRunLoopRunInMode on the
// thread that is waiting in Control.
func controlDone(refcon uintptr, result uint32, arg0 uintptr) uintptr {
	controlMu.Lock()
	if r := controlPending[refcon]; r != nil {
		r.done, r.result, r.n = true, result, int(arg0)
	}
	controlMu.Unlock()
	return 0
}

func (d *darwinDevice) Control(reqType, request uint8, value, index uint16, data []byte, timeout time.Duration) (int, error) {
	d.mu.Lock()
	defer d.mu.Unlock()
	if d.closed {
		return 0, ErrDisconnected
	}
	if len(data) > len(d.ctrlBuf) {
		return 0, fmt.Errorf("usb: control request of %d bytes is larger than %d", len(data), len(d.ctrlBuf))
	}
	in := reqType&0x80 != 0
	if !in {
		copy(d.ctrlBuf, data)
	}
	ms := uint32(timeout / time.Millisecond)
	// d.req lives in d and d.ctrlBuf outside the Go heap, so both addresses
	// stay valid until the request completes, however late that is.
	d.req = devRequestTO{
		RequestType:       reqType,
		Request:           request,
		Value:             value,
		Index:             index,
		Length:            uint16(len(data)),
		Data:              unsafe.Pointer(&d.ctrlBuf[0]),
		NoDataTimeout:     ms,
		CompletionTimeout: ms,
	}
	req := d.req

	// The completion arrives on this thread's run loop.
	runtime.LockOSThread()
	defer runtime.UnlockOSThread()
	rl := cfRunLoopGetCurrent()
	cfRunLoopAddSource(rl, d.csrc, runLoopDefaultMode)
	defer cfRunLoopRemoveSource(rl, d.csrc, runLoopDefaultMode)

	res := &controlResult{}
	controlMu.Lock()
	controlNextID++
	id := controlNextID
	controlPending[id] = res
	controlMu.Unlock()
	defer func() {
		controlMu.Lock()
		delete(controlPending, id)
		controlMu.Unlock()
	}()

	start := time.Now()
	if ret := d.deviceRequestAsyncTO(d.dev, &d.req, controlCallback, id); ret != kIOReturnSuccess {
		traceControl(&req, ret, start, data)
		return 0, ioErr("usb: control", ret)
	}
	// The kernel enforces the timeout and reports it through the callback.
	// Should that never come, pipe zero is aborted, which completes the
	// request; after a further second the wait is given up.
	deadline := start.Add(timeout + time.Second)
	aborted := false
	for {
		controlMu.Lock()
		done, ret, n := res.done, res.result, res.n
		controlMu.Unlock()
		if done {
			traceControl(&req, ret, start, data)
			if ret == kIOReturnAborted {
				ControlAborts.Add(1)
			}
			if ret != kIOReturnSuccess {
				return 0, ioErr("usb: control", ret)
			}
			if n > len(data) {
				n = len(data)
			}
			if in {
				copy(data, d.ctrlBuf[:n])
			}
			return n, nil
		}
		if time.Now().After(deadline) {
			if aborted {
				traceControl(&req, kIOUSBTransactionTimeout, start, data)
				return 0, ioErr("usb: control", kIOUSBTransactionTimeout)
			}
			d.abortPipeZero(d.dev)
			aborted = true
			deadline = time.Now().Add(time.Second)
		}
		cfRunLoopRunInMode(runLoopDefaultMode, 0.05, true)
	}
}

// Async read completions are routed from one process-wide C callback to the
// owning stream via the refcon (stream id << 8 | buffer index).
type darwinStream struct {
	d        *darwinDevice
	id       uintptr
	pipe     uint8
	mem      []byte
	bufSize  int
	fn       func([]byte)
	inflight int
	lastData time.Time
	err      error
}

var (
	streamsMu    sync.Mutex
	streams      = map[uintptr]*darwinStream{}
	nextStreamID uintptr
)

func (s *darwinStream) submit(i int) {
	buf := uintptr(unsafe.Pointer(&s.mem[i*s.bufSize]))
	ret := s.d.readPipeAsync(s.d.intf, s.pipe, buf, uint32(s.bufSize), readCallback, s.id<<8|uintptr(i))
	if ret != kIOReturnSuccess {
		if s.err == nil {
			s.err = ioErr("usb: ReadPipeAsync", ret)
		}
		return
	}
	s.inflight++
}

// readPipeCallback is IOAsyncCallback1; it runs on the stream's own thread,
// inside CFRunLoopRunInMode.
func readPipeCallback(refcon uintptr, result uint32, arg0 uintptr) uintptr {
	streamsMu.Lock()
	s := streams[refcon>>8]
	streamsMu.Unlock()
	if s == nil {
		return 0
	}
	s.inflight--
	if result != kIOReturnSuccess {
		if s.err == nil {
			s.err = ioErr("usb: transfer failed", result)
		}
		return 0
	}
	if s.err != nil {
		return 0 // shutting down; let the queue drain
	}
	i := int(refcon & 0xff)
	if n := int(arg0); n > 0 {
		off := i * s.bufSize
		s.fn(s.mem[off : off+n])
		s.lastData = time.Now()
	}
	s.submit(i)
	return 0
}

func (d *darwinDevice) ReadStream(ctx context.Context, ep uint8, bufSize, numBufs int, stall time.Duration, fn func([]byte)) error {
	pipe, ok := d.pipes[ep]
	if !ok {
		return fmt.Errorf("usb: endpoint 0x%02x not found", ep)
	}
	if numBufs > 255 {
		return errors.New("usb: too many stream buffers")
	}
	if !d.streaming.CompareAndSwap(false, true) {
		return errors.New("usb: stream already running")
	}
	defer d.streaming.Store(false)

	// Completions are delivered through this thread's run loop.
	runtime.LockOSThread()
	defer runtime.UnlockOSThread()

	mem, err := syscall.Mmap(-1, 0, bufSize*numBufs, syscall.PROT_READ|syscall.PROT_WRITE, syscall.MAP_ANON|syscall.MAP_PRIVATE)
	if err != nil {
		return fmt.Errorf("usb: mmap stream buffers: %w", err)
	}

	s := &darwinStream{d: d, pipe: pipe, mem: mem, bufSize: bufSize, fn: fn, lastData: time.Now()}
	streamsMu.Lock()
	nextStreamID++
	s.id = nextStreamID
	streams[s.id] = s
	streamsMu.Unlock()

	rl := cfRunLoopGetCurrent()
	cfRunLoopAddSource(rl, d.src, runLoopDefaultMode)

	defer func() {
		if s.inflight > 0 {
			d.abortPipe(d.intf, pipe)
			deadline := time.Now().Add(time.Second)
			for s.inflight > 0 && time.Now().Before(deadline) {
				cfRunLoopRunInMode(runLoopDefaultMode, 0.05, true)
			}
		}
		cfRunLoopRemoveSource(rl, d.src, runLoopDefaultMode)
		streamsMu.Lock()
		delete(streams, s.id)
		streamsMu.Unlock()
		if s.inflight == 0 {
			syscall.Munmap(mem)
		}
		// else: leak the mapping rather than let the kernel write into reused memory.
	}()

	for i := 0; i < numBufs; i++ {
		s.submit(i)
	}

	for {
		if s.err != nil {
			return s.err
		}
		if err := ctx.Err(); err != nil {
			s.err = err
			return err
		}
		if time.Since(s.lastData) > stall {
			s.err = ErrStall
			return ErrStall
		}
		cfRunLoopRunInMode(runLoopDefaultMode, 0.1, true)
	}
}

func (d *darwinDevice) Reset() error {
	d.mu.Lock()
	defer d.mu.Unlock()
	if d.closed || d.dev == 0 {
		return ErrDisconnected
	}
	if ret := d.resetDevice(d.dev); ret != kIOReturnSuccess {
		return ioErr("usb: ResetDevice", ret)
	}
	return nil
}

func (d *darwinDevice) Close() error {
	d.mu.Lock()
	defer d.mu.Unlock()
	if d.closed {
		return nil
	}
	d.closed = true
	if d.src != 0 {
		cfRelease(d.src)
		d.src = 0
	}
	if d.csrc != 0 {
		cfRelease(d.csrc)
		d.csrc = 0
	}
	if d.intf != 0 {
		if d.interfaceClose != nil {
			d.interfaceClose(d.intf)
		}
		release(d.intf)
		d.intf = 0
	}
	if d.dev != 0 {
		if d.deviceClose != nil {
			d.deviceClose(d.dev)
		}
		release(d.dev)
		d.dev = 0
	}
	return nil
}

// controlTrace prints every control request with its duration and result
// when ERTD_USB_TRACE is set: a debugging aid for device lock-ups.
var controlTrace = os.Getenv("ERTD_USB_TRACE") != ""

func traceControl(req *devRequestTO, ret uint32, start time.Time, data []byte) {
	if !controlTrace {
		return
	}
	took := time.Since(start)
	out := ""
	if req.RequestType&0x80 == 0 {
		out = fmt.Sprintf(" data=% x", data)
	}
	fmt.Fprintf(os.Stderr, "usb %s type=%02x req=%d value=%04x index=%04x len=%d%s -> 0x%08x in %v\n",
		start.Format("15:04:05.000000"), req.RequestType, req.Request, req.Value, req.Index, req.Length, out, ret, took.Round(10*time.Microsecond))
}
