package track

import "math"

// Kalman filter for one box, as in DeepSORT/ByteTrack: state (cx, cy, a, h, vcx, vcy, va, vh)
// with a = w/h, constant velocity, noise proportional to the box height. Velocities are per
// nominal frame; predict takes the number of nominal frames since the last call, so uneven
// frame times (dropped frames, keyframe-only decoding) still move the box the right amount.

type kalman struct {
	wPos, wVel float64 // std weights of position and velocity, relative to h
}

type kstate struct {
	mean [8]float64
	cov  [8][8]float64
}

func (k kalman) initiate(z [4]float64) kstate {
	var s kstate
	copy(s.mean[:4], z[:])
	h := z[3]
	std := [8]float64{
		2 * k.wPos * h, 2 * k.wPos * h, 1e-2, 2 * k.wPos * h,
		10 * k.wVel * h, 10 * k.wVel * h, 1e-5, 10 * k.wVel * h,
	}
	for i, v := range std {
		s.cov[i][i] = v * v
	}
	return s
}

// predict advances the state by steps nominal frames: mean = F·mean, cov = F·cov·Fᵀ + Q,
// with F = [[I, steps·I], [0, I]] and Q growing linearly with steps.
func (k kalman) predict(s *kstate, steps float64) {
	h := s.mean[3]
	q := [8]float64{k.wPos * h, k.wPos * h, 1e-2, k.wPos * h, k.wVel * h, k.wVel * h, 1e-5, k.wVel * h}
	for i := range 4 {
		s.mean[i] += steps * s.mean[i+4]
	}
	var fp [8][8]float64
	for i := range 8 {
		for j := range 8 {
			v := s.cov[i][j]
			if i < 4 {
				v += steps * s.cov[i+4][j]
			}
			fp[i][j] = v
		}
	}
	for i := range 8 {
		for j := range 8 {
			v := fp[i][j]
			if j < 4 {
				v += steps * fp[i][j+4]
			}
			s.cov[i][j] = v
		}
	}
	for i := range 8 {
		s.cov[i][i] += steps * q[i] * q[i]
	}
}

// update corrects the state with a measured box z = (cx, cy, a, h). The measurement matrix
// picks the first four components, so H·P·Hᵀ = P[:4,:4] and P·Hᵀ = P[:,:4].
func (k kalman) update(s *kstate, z [4]float64) {
	h := s.mean[3]
	r := [4]float64{k.wPos * h, k.wPos * h, 1e-1, k.wPos * h}
	var sm [4][4]float64 // S = H·P·Hᵀ + R, the innovation covariance
	for i := range 4 {
		for j := range 4 {
			sm[i][j] = s.cov[i][j]
		}
		sm[i][i] += r[i] * r[i]
	}
	si, ok := inv4(sm)
	if !ok {
		return
	}
	var gain [8][4]float64 // K = P·Hᵀ·S⁻¹, the Kalman gain
	for i := range 8 {
		for j := range 4 {
			var v float64
			for m := range 4 {
				v += s.cov[i][m] * si[m][j]
			}
			gain[i][j] = v
		}
	}
	var y [4]float64
	for i := range 4 {
		y[i] = z[i] - s.mean[i]
	}
	for i := range 8 {
		for j := range 4 {
			s.mean[i] += gain[i][j] * y[j]
		}
	}
	// cov −= K·S·Kᵀ, and K·S·Kᵀ = K·H·P = K·P[:4,:]
	var nc [8][8]float64
	for i := range 8 {
		for j := range 8 {
			v := s.cov[i][j]
			for m := range 4 {
				v -= gain[i][m] * s.cov[m][j]
			}
			nc[i][j] = v
		}
	}
	s.cov = nc
}

// gate is the squared Mahalanobis distance between the predicted box centre and the
// measured one z, using the projected covariance of (cx, cy) (position only, 2 dof),
// widened by slack × h and floor.
func (k kalman) gate(s *kstate, z [4]float64, slack, floor float64) float64 {
	r := k.wPos * s.mean[3]
	sl := math.Hypot(slack*s.mean[3], floor)
	a := s.cov[0][0] + r*r + sl*sl
	b := s.cov[0][1]
	c := s.cov[1][0]
	d := s.cov[1][1] + r*r + sl*sl
	det := a*d - b*c
	if det <= 0 {
		return 0
	}
	x := z[0] - s.mean[0]
	y := z[1] - s.mean[1]
	// [x y]·S⁻¹·[x y]ᵀ with S⁻¹ = [[d, −b], [−c, a]] / det
	return (x*(d*x-b*y) + y*(-c*x+a*y)) / det
}

// footGate is the squared Mahalanobis distance between the predicted foot point (bottom
// centre: cx, cy + h/2) and the measured one, from the projected covariance (2 dof).
// The feet stay put when a person crouches or stands up, while the box's centre jumps;
// gating on the feet lets posture changes through and still stops a box that slides
// sideways onto a parked car.
func (k kalman) footGate(s *kstate, z [4]float64, slack, floor float64) float64 {
	r := k.wPos * s.mean[3]
	c := s.cov
	// S = P[:4,:4] + R, then J·S·Jᵀ with J = [[1,0,0,0],[0,1,0,½]].
	s00 := c[0][0] + r*r
	s11 := c[1][1] + r*r
	s33 := c[3][3] + r*r
	sl := math.Hypot(slack*s.mean[3], floor)
	a := s00 + sl*sl
	b := c[0][1] + 0.5*c[0][3]
	d := s11 + c[1][3] + 0.25*s33 + sl*sl
	det := a*d - b*b
	if det <= 0 {
		return 0
	}
	x := z[0] - s.mean[0]
	y := (z[1] + z[3]/2) - (s.mean[1] + s.mean[3]/2)
	return (x*(d*x-b*y) + y*(-b*x+a*y)) / det
}

// poseGate is the gate used to match: the smaller of the centre and foot distances. The
// feet stay put when a person crouches or stands up (the centre jumps); the centre stays put
// when the box's bottom is cut or merged with an overlapping object (the feet jump). Both
// include x, so a box sliding sideways onto another object is still refused. slack is an
// extra position std relative to the box height (Config.GateSlack), floor an absolute one
// (Config.GateFloor).
func (k kalman) poseGate(s *kstate, z [4]float64, slack, floor float64) float64 {
	return min(k.gate(s, z, slack, floor), k.footGate(s, z, slack, floor))
}

// inv4 inverts a 4×4 matrix by Gauss–Jordan elimination with partial pivoting.
func inv4(a [4][4]float64) ([4][4]float64, bool) {
	var inv [4][4]float64
	for i := range 4 {
		inv[i][i] = 1
	}
	for c := range 4 {
		p := c
		for r := c + 1; r < 4; r++ {
			if math.Abs(a[r][c]) > math.Abs(a[p][c]) {
				p = r
			}
		}
		if math.Abs(a[p][c]) < 1e-18 {
			return inv, false
		}
		a[c], a[p] = a[p], a[c]
		inv[c], inv[p] = inv[p], inv[c]
		d := a[c][c]
		for j := range 4 {
			a[c][j] /= d
			inv[c][j] /= d
		}
		for r := range 4 {
			if r == c {
				continue
			}
			f := a[r][c]
			for j := range 4 {
				a[r][j] -= f * a[c][j]
				inv[r][j] -= f * inv[c][j]
			}
		}
	}
	return inv, true
}
