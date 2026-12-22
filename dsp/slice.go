package dsp

// Patterns is what SliceGroups looks for in the shift registers: a register
// v matches if v&Mask1 == Value1 or v&Mask2 == Value2.
type Patterns struct {
	Mask1, Value1, Mask2, Value2 uint32
}

// NewPatterns returns the patterns SliceGroups is to look for.
func NewPatterns(mask1, value1, mask2, value2 uint32) *Patterns {
	return &Patterns{Mask1: mask1, Value1: value1, Mask2: mask2, Value2: value2}
}

// SliceGroups slices values into bits. f is taken in groups of len(sr)
// values; sr holds one shift register per position in the group, and each
// is shifted left and takes a 1 if its value in the group is above zero.
// At most groups groups are sliced, stopping after the first in which some
// register matches pat. It returns how many were sliced and whether the
// last of them matched; the registers are then as that group left them.
func SliceGroups(f []float32, sr []uint32, groups int, pat *Patterns) (done int, hit bool) {
	n := len(sr)
	if groups <= 0 || n == 0 {
		return 0, false
	}
	f = f[:groups*n]
	if haveVector && !noVector && n%4 == 0 {
		return sliceVec(f, sr, groups, pat)
	}
	for done < groups {
		g := f[done*n : done*n+n]
		for j, fv := range g {
			v := sr[j] << 1
			if fv > 0 {
				v |= 1
			}
			sr[j] = v
			if v&pat.Mask1 == pat.Value1 || v&pat.Mask2 == pat.Value2 {
				hit = true
			}
		}
		done++
		if hit {
			break
		}
	}
	return done, hit
}
