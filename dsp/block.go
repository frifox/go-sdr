package dsp

// BlockPower takes one capture that stands by itself, such as the block a
// sweeping radio delivers from one tuning, and writes the mean power of each
// of the M channels to out, in the order of Process's rows.
//
// Unlike Process it takes nothing from earlier calls and leaves nothing for
// later ones, and it only computes frames whose windows lie wholly inside
// the capture: nothing is spent on filling the filter, which Process, begun
// afresh for every block, spends on its first 2P-1 frames. The frames are
// spread evenly over the capture, at most hop samples apart: c.Hop gives the
// overlap Process works with, and c.M halves the work for nearly the same
// smoothing, since frames half a channel apart share seven eighths of their
// samples when P is 4.
//
// It returns the number of frames averaged: 0, with out untouched, if the
// capture is shorter than one window (M*P samples). The estimate of the
// receiver's DC offset carries over from one capture to the next. A filter
// bank used this way must be Reset before Process is used on it again.
//
// After Resample the capture is brought to the filter bank's rate first,
// each one by itself: the first few samples of the result, which the
// resampler's filter makes partly from the silence before the capture, are
// left out, and a window is M*P samples at the higher rate.
func (c *Channelizer) BlockPower(iq []byte, hop int, out []float32) int {
	m, p := c.M, c.P
	n := len(iq) / 2
	if hop < 1 || n == 0 {
		return 0
	}
	_ = out[m-1]
	var re, im []float32
	if rs := c.rs; rs != nil {
		rs.reset()
		inRe, inIm := rs.stage(n)
		c.convert(iq[:2*n], inRe, inIm)
		count := rs.pending()
		if cap(c.re) < count {
			c.re, c.im = make([]float32, count), make([]float32, count)
		}
		re, im = c.re[:count], c.im[:count]
		rs.run(re, im)
		// The outputs that lie within the filter's reach of the start.
		skip := ((rsTaps/2-1)*rs.l + rs.m - 1) / rs.m
		if skip > count {
			skip = count
		}
		re, im = re[skip:], im[skip:]
		n = len(re)
	} else {
		if cap(c.re) < n {
			c.re, c.im = make([]float32, n), make([]float32, n)
		}
		re, im = c.re[:n], c.im[:n]
		c.convert(iq[:2*n], re, im)
	}
	c.re, c.im, c.have = c.re[:0], c.im[:0], 0 // Process must not go on from this

	span := n - m*p // where the last window starts
	if span < 0 {
		return 0
	}
	frames := span/hop + 1
	if span%hop != 0 {
		frames++ // so that the end of the capture is used too
	}
	vector := c.flat != nil
	if vector {
		frames = (frames + 3) &^ 3 // the kernels take frames four at a time
	}
	// start returns where frame f's window begins.
	start := func(f int) int {
		if frames == 1 {
			return 0
		}
		return f * span / (frames - 1)
	}

	if len(c.blockAcc) < m {
		c.blockAcc = make([]float32, m)
	}
	acc := c.blockAcc[:m]
	clear(acc)
	s := c.scratch[0]
	if vector {
		if len(c.blockPw) < 4*m {
			c.blockPw = make([]float32, 4*m)
		}
		pw := c.blockPw[:4*m]
		for ch := range s.rows {
			s.rows[ch] = &pw[4*ch]
		}
		for f := 0; f < frames; f += 4 {
			for l := 0; l < 4; l++ {
				at := start(f + l)
				polyphaseVec(s.rowRe[l*m:], s.rowIm[l*m:], c.flat, re[at:], im[at:], m, p)
			}
			c.lanes(s)
			powerVec(s.vRe, s.vIm, s.rows, 0, m)
			for ch := range acc {
				q := pw[4*ch : 4*ch+4 : 4*ch+4]
				acc[ch] += q[0] + q[1] + q[2] + q[3]
			}
		}
	} else {
		fr, fi := s.re[:m], s.im[:m]
		for f := 0; f < frames; f++ {
			c.frame(s, re, im, start(f))
			for ch := range acc {
				acc[ch] += fr[ch]*fr[ch] + fi[ch]*fi[ch]
			}
		}
	}
	scale := 1 / float32(frames)
	for ch, v := range acc {
		out[ch] = v * scale
	}
	return frames
}
