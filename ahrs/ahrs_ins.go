package ahrs

import "math"

// INSAHRS is a GPS-aided inertial attitude reference.  The gyro carries the
// attitude from one sample to the next; the accelerometer, turned into the
// earth frame by that attitude and integrated, predicts the velocity; the GPS
// velocity checks the prediction, and what they disagree by corrects the
// attitude and the gyro bias.  It is an error-state Kalman filter of nine
// states: the attitude error (aircraft frame), the velocity (earth frame) and
// the gyro bias (sensor frame).
//
// Unlike KalmanState it has no airspeed, wind or angle-of-attack states.  A
// pull, a zoom or a turn shows in the GPS velocity as what it is, an
// acceleration, so there is nothing the filter could trade against the
// attitude, and turbulence is acceleration measured, not noise.  For the same
// reason it needs a prompt vertical speed: a VSI-smoothed one lags a zoom by
// seconds and drags the pitch with it.
//
// It takes the Measurement the daemon builds for SimpleState, with
// SimpleState's conventions: the accelerometer reads +1 g up at rest and is
// scaled by |C|, D is the gyro zero-rate, and the sensor quaternion f carries a
// chip-frame vector into the aircraft frame (rotateByF).  It does not use the
// magnetometer: heading comes from the GPS track, at start and, weakly, in
// steady flight ("TrackSigma", degrees; 0 turns it off).  Standing still
// without a fix, as on the bench, it takes the velocity to be zero until a GPS
// velocity has been seen, as KalmanAHRS does.
//
// The weights follow the flight:
//   - the gyro's noise grows with the rotation rate, for its scale-factor and
//     misalignment errors ("GyroScaleSigma"), so a fast roll leaves the
//     attitude honestly uncertain and the GPS pulls it back quickly;
//   - the accelerometer's follows the vibration it measures, the spread of its
//     sample-to-sample change in magnitude, which motion barely moves;
//   - a GPS velocity further from the prediction than its statistics allow (lag
//     in a figure, a glitch) is weighed down in proportion rather than yanking
//     the attitude.
//
// Valid reports whether the tilt is known to within "MaxAttitudeSigma" degrees
// and the GPS velocity has kept agreeing with the prediction.
type INSAHRS struct {
	State // E: attitude; F: sensor quaternion; D: gyro zero-rate estimate (sensor frame, deg/s); T

	needsInit, yawKnown, flown bool
	aNorm                      float64
	c, d                       [3]float64          // calibrations as given
	v                          [3]float64          // velocity, earth frame (east, north, up), kt
	p                          [insN][insN]float64 // error covariance, see insTheta
	tw, tz                     float64             // times of the last GPS fix and zero-velocity update used
	vib, lastF                 float64             // accelerometer vibration variance, g^2; last |f|, g
	nis                        float64             // smoothed normalised GPS velocity innovation

	gyroNoise, gyroScale, biasNoise, accelNoise float64
	velSigma, vertSigma, trackSigma, maxSigma   float64

	w, f                      [3]float64 // last body rate (rad/s) and specific force (g), aircraft frame
	slipSkid, gLoad, turnRate float64
	logMap                    map[string]interface{}
}

// Error-state layout: attitude error (rad, aircraft frame), velocity (kt,
// earth frame), gyro bias (rad/s, sensor frame).
const (
	insN     = 9
	insTheta = 0
	insVel   = 3
	insBias  = 6

	insYawGS      = 10.0  // kt: ground speed at which the GPS track becomes the heading
	insTrackGS    = 40.0  // kt: ground speed above which the track aids heading
	insGate       = 11.34 // chi-square, 3 dof, 99%: a GPS velocity beyond it is weighed down
	insNISLimit   = 15.0  // smoothed normalised innovation above which the attitude is not valid
	insNISAlpha   = 0.05  // smoothing of the normalised innovation, per GPS update
	insVibTau     = 2.0   // s: time constant of the vibration estimate
	insZeroVelDT  = 0.2   // s between zero-velocity updates while standing still
	insZeroVelSD  = 0.5   // kt
	insTiltSD0    = 3.0   // deg: initial tilt uncertainty
	insYawSD0     = 30.0  // deg: heading uncertainty before the track gives it
	insYawSDTrack = 10.0  // deg: heading uncertainty once the track has given it
	insVelSD0     = 2.0   // kt
	insBiasSD0    = 1.0   // deg/s: a cold gyro is out by this much from a warm calibration
)

var _ AHRSProvider = (*INSAHRS)(nil)

// NewINSAHRS returns an INSAHRS that initialises itself on the first Compute.
func NewINSAHRS() *INSAHRS {
	s := &INSAHRS{
		needsInit:  true,
		aNorm:      1,
		gyroNoise:  0.3,  // deg/s per sqrt(s), vibration included
		gyroScale:  0.03, // of the rotation rate
		biasNoise:  0.02, // deg/s per sqrt(s): the zero-rate drifts with temperature
		accelNoise: 0.05, // g per sqrt(s)
		velSigma:   1.0,  // kt
		vertSigma:  2.0,  // kt
		trackSigma: 10.0, // deg
		maxSigma:   5.0,  // deg
		logMap:     make(map[string]interface{}),
	}
	s.F0 = 1
	s.calcRotationMatrices()
	return s
}

// SetConfig sets the noises described in the type comment: "GyroNoise" (deg/s
// per sqrt(s)), "GyroScaleSigma" (fraction of the rate), "GyroBiasNoise" (deg/s
// per sqrt(s)), "AccelNoise" (g per sqrt(s)), "GPSVelocitySigma" and
// "GPSVerticalSigma" (kt), "TrackSigma" and "MaxAttitudeSigma" (deg).  They
// take effect at once.
func (s *INSAHRS) SetConfig(configMap map[string]float64) {
	for k, p := range map[string]*float64{
		"GyroNoise": &s.gyroNoise, "GyroScaleSigma": &s.gyroScale, "GyroBiasNoise": &s.biasNoise,
		"AccelNoise": &s.accelNoise, "GPSVelocitySigma": &s.velSigma, "GPSVerticalSigma": &s.vertSigma,
		"TrackSigma": &s.trackSigma, "MaxAttitudeSigma": &s.maxSigma,
	} {
		if v, ok := configMap[k]; ok && v >= 0 {
			*p = v
		}
	}
}

// SetSensorQuaternion sets the sensor quaternion, as SimpleState takes it.
func (s *INSAHRS) SetSensorQuaternion(f *[4]float64) {
	n := math.Sqrt(f[0]*f[0] + f[1]*f[1] + f[2]*f[2] + f[3]*f[3])
	if n == 0 {
		return
	}
	s.F0, s.F1, s.F2, s.F3 = f[0]/n, f[1]/n, f[2]/n, f[3]/n
	s.calcRotationMatrices()
}

// GetSensorQuaternion returns the sensor quaternion.
func (s *INSAHRS) GetSensorQuaternion() *[4]float64 {
	return &[4]float64{s.F0, s.F1, s.F2, s.F3}
}

// SetCalibrations takes the accelerometer reading at level c, whose norm
// becomes the accelerometer scale, and the gyro zero-rate d, which restarts
// the bias estimate.
func (s *INSAHRS) SetCalibrations(c, d *[3]float64) {
	if c != nil {
		s.c = *c
		if n := math.Sqrt(c[0]*c[0] + c[1]*c[1] + c[2]*c[2]); n > 0.5 {
			s.aNorm = n
		} else {
			s.aNorm = 1
		}
	}
	if d != nil {
		s.d = *d
		s.D1, s.D2, s.D3 = d[0], d[1], d[2]
	}
}

// GetCalibrations returns the calibrations as given to SetCalibrations.
func (s *INSAHRS) GetCalibrations() (c, d *[3]float64) {
	cc, dd := s.c, s.d
	return &cc, &dd
}

// Reset restarts the filter on the next Compute.
func (s *INSAHRS) Reset() {
	s.needsInit = true
}

// Compute runs a predict/update cycle, initialising first when needed.
func (s *INSAHRS) Compute(m *Measurement) {
	if !m.SValid {
		return
	}
	dt := m.T - s.T
	if s.needsInit || dt > maxDT || dt < 0 {
		s.initialise(m)
		return
	}
	if dt < minDT {
		return
	}
	s.predict(m, dt)

	gs := math.Hypot(m.W1, m.W2)
	if m.WValid && gs > minGS {
		s.flown = true
	}
	switch {
	case m.WValid && m.TW > s.tw:
		s.tw = m.TW
		track := math.Atan2(m.W1, m.W2)
		if !s.yawKnown && gs > insYawGS {
			s.alignHeading(track)
		}
		s.updateVelocity([3]float64{m.W1, m.W2, m.W3}, [3]float64{s.velSigma, s.velSigma, s.vertSigma})
		roll, pitch, _ := FromQuaternion(s.E0, s.E1, s.E2, s.E3)
		rate := math.Sqrt(s.w[0]*s.w[0]+s.w[1]*s.w[1]+s.w[2]*s.w[2]) / Deg
		if s.yawKnown && s.trackSigma > 0 && gs > insTrackGS &&
			math.Abs(roll) < 30*Deg && math.Abs(pitch) < 30*Deg && rate < 5 {
			s.updateHeading(track, s.trackSigma*Deg)
		}
	case !m.WValid && !s.flown && m.T-s.tz >= insZeroVelDT:
		// Standing still until proven otherwise, see the type comment.
		s.tz = m.T
		s.updateVelocity([3]float64{}, [3]float64{insZeroVelSD, insZeroVelSD, insZeroVelSD})
	}
	s.T = m.T
	s.updateOutputs(m)
}

// initialise starts the filter from m: tilt from the accelerometer, heading
// from the GPS track when it means anything, velocity from the GPS.
func (s *INSAHRS) initialise(m *Measurement) {
	f1, f2, f3 := s.rotateByF(m.A1/s.aNorm, m.A2/s.aNorm, m.A3/s.aNorm)
	n := math.Sqrt(f1*f1 + f2*f2 + f3*f3)
	if n < 0.1 {
		return // no gravity to level on
	}
	w1, w2, w3 := s.rotateByF((m.B1-s.d[0])*Deg, (m.B2-s.d[1])*Deg, (m.B3-s.d[2])*Deg)
	s.w, s.f = [3]float64{w1, w2, w3}, [3]float64{f1, f2, f3}
	roll := math.Atan2(f2, f3)
	pitch := math.Asin(math.Max(-1, math.Min(1, f1/n)))
	heading := 0.0
	s.yawKnown = false
	s.flown = false
	s.v = [3]float64{}
	if m.WValid {
		s.v = [3]float64{m.W1, m.W2, m.W3}
		if math.Hypot(m.W1, m.W2) > insYawGS {
			heading, s.yawKnown = math.Atan2(m.W1, m.W2), true
		}
	}
	s.E0, s.E1, s.E2, s.E3 = ToQuaternion(roll, pitch, heading)
	s.calcRotationMatrices()
	s.D1, s.D2, s.D3 = s.d[0], s.d[1], s.d[2]

	s.p = [insN][insN]float64{}
	yawSD := insYawSD0
	if s.yawKnown {
		yawSD = insYawSDTrack
	}
	s.setAttitudeCovariance(insTiltSD0*Deg, yawSD*Deg)
	for i := 0; i < 3; i++ {
		s.p[insVel+i][insVel+i] = insVelSD0 * insVelSD0
		s.p[insBias+i][insBias+i] = insBiasSD0 * Deg * insBiasSD0 * Deg
	}
	s.T, s.tw, s.tz = m.T, m.TW, m.T
	s.vib, s.lastF, s.nis = 0, n, 0
	s.needsInit = false
	s.updateOutputs(m)
}

// up is the earth's vertical in the aircraft frame.
func (s *INSAHRS) up() [3]float64 {
	return [3]float64{s.e31, s.e32, s.e33}
}

// setAttitudeCovariance sets the attitude block to tilt and heading
// uncertainties tiltSD and yawSD (rad): heading is rotation about the vertical.
func (s *INSAHRS) setAttitudeCovariance(tiltSD, yawSD float64) {
	u := s.up()
	for i := 0; i < 3; i++ {
		for j := 0; j < 3; j++ {
			d := 0.0
			if i == j {
				d = 1
			}
			s.p[insTheta+i][insTheta+j] = tiltSD*tiltSD*(d-u[i]*u[j]) + yawSD*yawSD*u[i]*u[j]
		}
	}
}

// alignHeading turns the attitude to heading track (rad) and resets the
// heading uncertainty, keeping the tilt and what is known about it.
func (s *INSAHRS) alignHeading(track float64) {
	roll, pitch, _ := FromQuaternion(s.E0, s.E1, s.E2, s.E3)
	s.E0, s.E1, s.E2, s.E3 = ToQuaternion(roll, pitch, track)
	s.calcRotationMatrices()
	u := s.up()
	// Project the heading out of the attitude error: (I - uu^T) on its rows
	// and columns, then put back the track's uncertainty.
	var pr [3][3]float64
	for i := 0; i < 3; i++ {
		for j := 0; j < 3; j++ {
			d := 0.0
			if i == j {
				d = 1
			}
			pr[i][j] = d - u[i]*u[j]
		}
	}
	var np [insN][insN]float64
	for i := 0; i < insN; i++ {
		for j := 0; j < insN; j++ {
			var x float64
			switch {
			case i < 3 && j < 3:
				for a := 0; a < 3; a++ {
					for b := 0; b < 3; b++ {
						x += pr[i][a] * s.p[a][b] * pr[b][j]
					}
				}
				x += insYawSDTrack * Deg * insYawSDTrack * Deg * u[i] * u[j]
			case i < 3:
				for a := 0; a < 3; a++ {
					x += pr[i][a] * s.p[a][j]
				}
			case j < 3:
				for b := 0; b < 3; b++ {
					x += s.p[i][b] * pr[b][j]
				}
			default:
				x = s.p[i][j]
			}
			np[i][j] = x
		}
	}
	s.p = np
	s.yawKnown = true
}

// predict carries the attitude, velocity and covariance forward by dt with the
// gyro and accelerometer of m.  The samples are instants, so the step uses the
// mean of this one and the last: at 180 deg/s the rate of either end alone
// would put the attitude 4 deg ahead or behind.
func (s *INSAHRS) predict(m *Measurement, dt float64) {
	n1, n2, n3 := s.rotateByF((m.B1-s.D1)*Deg, (m.B2-s.D2)*Deg, (m.B3-s.D3)*Deg)
	a1, a2, a3 := s.rotateByF(m.A1/s.aNorm, m.A2/s.aNorm, m.A3/s.aNorm)
	w1, w2, w3 := (n1+s.w[0])/2, (n2+s.w[1])/2, (n3+s.w[2])/2
	f1, f2, f3 := (a1+s.f[0])/2, (a2+s.f[1])/2, (a3+s.f[2])/2
	s.w, s.f = [3]float64{n1, n2, n3}, [3]float64{a1, a2, a3}

	// Vibration: the spread of the sample-to-sample change in |f|.
	fn := math.Sqrt(a1*a1 + a2*a2 + a3*a3)
	df := fn - s.lastF
	s.lastF = fn
	s.vib += math.Min(dt/insVibTau, 1) * (df*df/2 - s.vib)

	// Transition of the error state over dt, with the attitude at the start.
	var phi [insN][insN]float64
	for i := 0; i < insN; i++ {
		phi[i][i] = 1
	}
	phi[0][1], phi[0][2] = w3*dt, -w2*dt // I - [w x] dt
	phi[1][0], phi[1][2] = -w3*dt, w1*dt
	phi[2][0], phi[2][1] = w2*dt, -w1*dt
	rf := [3][3]float64{{s.f11, s.f12, s.f13}, {s.f21, s.f22, s.f23}, {s.f31, s.f32, s.f33}}
	re := [3][3]float64{{s.e11, s.e12, s.e13}, {s.e21, s.e22, s.e23}, {s.e31, s.e32, s.e33}}
	fx := [3][3]float64{{0, -f3, f2}, {f3, 0, -f1}, {-f2, f1, 0}}
	for i := 0; i < 3; i++ {
		for j := 0; j < 3; j++ {
			phi[insTheta+i][insBias+j] = -rf[i][j] * dt
			var x float64
			for k := 0; k < 3; k++ {
				x += re[i][k] * fx[k][j]
			}
			phi[insVel+i][insTheta+j] = -G * x * dt
		}
	}

	// Velocity, then attitude.
	fe := [3]float64{
		re[0][0]*f1 + re[0][1]*f2 + re[0][2]*f3,
		re[1][0]*f1 + re[1][1]*f2 + re[1][2]*f3,
		re[2][0]*f1 + re[2][1]*f2 + re[2][2]*f3,
	}
	s.v[0] += G * fe[0] * dt
	s.v[1] += G * fe[1] * dt
	s.v[2] += G * (fe[2] - 1) * dt
	s.E0, s.E1, s.E2, s.E3 = QuaternionRotate(s.E0, s.E1, s.E2, s.E3, w1*dt, w2*dt, w3*dt)
	s.calcRotationMatrices()

	// P = phi P phi^T + Q.
	var tmp, np [insN][insN]float64
	for i := 0; i < insN; i++ {
		for j := 0; j < insN; j++ {
			var x float64
			for k := 0; k < insN; k++ {
				x += phi[i][k] * s.p[k][j]
			}
			tmp[i][j] = x
		}
	}
	for i := 0; i < insN; i++ {
		for j := 0; j < insN; j++ {
			var x float64
			for k := 0; k < insN; k++ {
				x += tmp[i][k] * phi[j][k]
			}
			np[i][j] = x
		}
	}
	rate2 := w1*w1 + w2*w2 + w3*w3
	qTheta := (s.gyroNoise*Deg*s.gyroNoise*Deg + s.gyroScale*s.gyroScale*rate2) * dt
	qVel := (s.accelNoise*G)*(s.accelNoise*G)*dt + (G*dt)*(G*dt)*s.vib
	qBias := s.biasNoise * Deg * s.biasNoise * Deg * dt
	for i := 0; i < 3; i++ {
		np[insTheta+i][insTheta+i] += qTheta
		np[insVel+i][insVel+i] += qVel
		np[insBias+i][insBias+i] += qBias
	}
	s.p = np
}

// updateVelocity fuses a velocity measurement z (kt, earth frame) of standard
// deviations sd.
func (s *INSAHRS) updateVelocity(z, sd [3]float64) {
	var y [3]float64
	for i := range y {
		y[i] = z[i] - s.v[i]
	}
	r := [3]float64{sd[0] * sd[0], sd[1] * sd[1], sd[2] * sd[2]}
	inn := func() (si [3][3]float64, nis float64, ok bool) {
		var sm [3][3]float64
		for i := 0; i < 3; i++ {
			for j := 0; j < 3; j++ {
				sm[i][j] = s.p[insVel+i][insVel+j]
			}
			sm[i][i] += r[i]
		}
		if si, ok = inverse3(sm); !ok {
			return
		}
		for i := 0; i < 3; i++ {
			for j := 0; j < 3; j++ {
				nis += y[i] * si[i][j] * y[j]
			}
		}
		return
	}
	si, nis, ok := inn()
	if !ok {
		return
	}
	s.nis += insNISAlpha * (nis - s.nis)
	if nis > insGate {
		for i := range r {
			r[i] *= nis / insGate
		}
		if si, _, ok = inn(); !ok {
			return
		}
	}
	// K = P H^T S^-1, H picking the velocity.
	var k [insN][3]float64
	for i := 0; i < insN; i++ {
		for j := 0; j < 3; j++ {
			var x float64
			for a := 0; a < 3; a++ {
				x += s.p[i][insVel+a] * si[a][j]
			}
			k[i][j] = x
		}
	}
	var h [3][insN]float64
	for i := 0; i < 3; i++ {
		h[i][insVel+i] = 1
	}
	s.correct(k[:], h[:], r[:], y[:])
}

// updateHeading fuses a heading measurement track (rad) of standard
// deviation sd (rad).
func (s *INSAHRS) updateHeading(track, sd float64) {
	_, _, psi := FromQuaternion(s.E0, s.E1, s.E2, s.E3)
	y := AngleDiff(track, psi)
	// Heading grows clockwise; a rotation by d (aircraft frame) turns the
	// aircraft about the vertical by u.d, counter-clockwise.
	u := s.up()
	var h [insN]float64
	h[insTheta], h[insTheta+1], h[insTheta+2] = -u[0], -u[1], -u[2]
	var phT [insN]float64
	var sv float64
	for i := 0; i < insN; i++ {
		for j := 0; j < insN; j++ {
			phT[i] += s.p[i][j] * h[j]
		}
		sv += h[i] * phT[i]
	}
	rv := sd * sd
	if y*y > 9*(sv+rv) { // beyond 3 sigma: a crab, a slip, or the track is not the heading
		rv = y*y/9 - sv
	}
	sv += rv
	k := make([][3]float64, insN)
	for i := 0; i < insN; i++ {
		k[i][0] = phT[i] / sv
	}
	s.correct(k, [][insN]float64{h}, []float64{rv}, []float64{y})
}

// correct applies the gain k (columns as many as the measurements, at most 3)
// for measurement matrix h, noise variances r and innovation y: the Joseph
// form of the covariance update, then the error injected into the state.
func (s *INSAHRS) correct(k [][3]float64, h [][insN]float64, r, y []float64) {
	nm := len(y)
	var dx [insN]float64
	for i := 0; i < insN; i++ {
		for j := 0; j < nm; j++ {
			dx[i] += k[i][j] * y[j]
		}
	}
	var a [insN][insN]float64 // I - K H
	for i := 0; i < insN; i++ {
		a[i][i] = 1
		for j := 0; j < insN; j++ {
			for m := 0; m < nm; m++ {
				a[i][j] -= k[i][m] * h[m][j]
			}
		}
	}
	var tmp, np [insN][insN]float64
	for i := 0; i < insN; i++ {
		for j := 0; j < insN; j++ {
			var x float64
			for l := 0; l < insN; l++ {
				x += a[i][l] * s.p[l][j]
			}
			tmp[i][j] = x
		}
	}
	for i := 0; i < insN; i++ {
		for j := 0; j < insN; j++ {
			var x float64
			for l := 0; l < insN; l++ {
				x += tmp[i][l] * a[j][l]
			}
			for m := 0; m < nm; m++ {
				x += k[i][m] * r[m] * k[j][m]
			}
			np[i][j] = x
		}
	}
	s.p = np

	s.E0, s.E1, s.E2, s.E3 = QuaternionRotate(s.E0, s.E1, s.E2, s.E3, dx[insTheta], dx[insTheta+1], dx[insTheta+2])
	s.calcRotationMatrices()
	for i := 0; i < 3; i++ {
		s.v[i] += dx[insVel+i]
	}
	s.D1 += dx[insBias] / Deg
	s.D2 += dx[insBias+1] / Deg
	s.D3 += dx[insBias+2] / Deg
}

// inverse3 inverts a 3x3 matrix.
func inverse3(m [3][3]float64) (inv [3][3]float64, ok bool) {
	det := m[0][0]*(m[1][1]*m[2][2]-m[1][2]*m[2][1]) -
		m[0][1]*(m[1][0]*m[2][2]-m[1][2]*m[2][0]) +
		m[0][2]*(m[1][0]*m[2][1]-m[1][1]*m[2][0])
	if math.Abs(det) < 1e-300 {
		return inv, false
	}
	inv[0][0] = (m[1][1]*m[2][2] - m[1][2]*m[2][1]) / det
	inv[0][1] = (m[0][2]*m[2][1] - m[0][1]*m[2][2]) / det
	inv[0][2] = (m[0][1]*m[1][2] - m[0][2]*m[1][1]) / det
	inv[1][0] = (m[1][2]*m[2][0] - m[1][0]*m[2][2]) / det
	inv[1][1] = (m[0][0]*m[2][2] - m[0][2]*m[2][0]) / det
	inv[1][2] = (m[0][2]*m[1][0] - m[0][0]*m[1][2]) / det
	inv[2][0] = (m[1][0]*m[2][1] - m[1][1]*m[2][0]) / det
	inv[2][1] = (m[0][1]*m[2][0] - m[0][0]*m[2][1]) / det
	inv[2][2] = (m[0][0]*m[1][1] - m[0][1]*m[1][0]) / det
	return inv, true
}

// tiltSigma is the uncertainty of the vertical, rad.
func (s *INSAHRS) tiltSigma() float64 {
	u := s.up()
	var tr, uPu float64
	for i := 0; i < 3; i++ {
		tr += s.p[insTheta+i][insTheta+i]
		for j := 0; j < 3; j++ {
			uPu += u[i] * s.p[insTheta+i][insTheta+j] * u[j]
		}
	}
	return math.Sqrt(math.Max(tr-uPu, 0))
}

// CalcRollPitchHeadingUncertainty returns the tilt uncertainty for both roll
// and pitch, and the heading's, rad.
func (s *INSAHRS) CalcRollPitchHeadingUncertainty() (droll, dpitch, dheading float64) {
	u := s.up()
	var uPu float64
	for i := 0; i < 3; i++ {
		for j := 0; j < 3; j++ {
			uPu += u[i] * s.p[insTheta+i][insTheta+j] * u[j]
		}
	}
	t := s.tiltSigma()
	return t, t, math.Sqrt(math.Max(uPu, 0))
}

// Valid reports whether the attitude is usable, see the type comment.
func (s *INSAHRS) Valid() bool {
	return !s.needsInit && s.tiltSigma() <= s.maxSigma*Deg && s.nis <= insNISLimit
}

// RollPitchHeading returns the attitude in radians; the heading is Invalid
// until the GPS track has given it.
func (s *INSAHRS) RollPitchHeading() (roll, pitch, heading float64) {
	roll, pitch, heading = FromQuaternion(s.E0, s.E1, s.E2, s.E3)
	if !s.yawKnown {
		heading = Invalid
	}
	return
}

// MagHeading is Invalid: the magnetometer is not used.
func (s *INSAHRS) MagHeading() float64 {
	return Invalid
}

// SlipSkid returns the slip/skid angle in degrees, as SimpleState reports it.
func (s *INSAHRS) SlipSkid() float64 {
	return s.slipSkid / Deg
}

// RateOfTurn returns the turn rate in degrees per second: the rotation about
// the vertical, positive turning right.
func (s *INSAHRS) RateOfTurn() float64 {
	return s.turnRate / Deg
}

// GLoad returns the load factor in g.
func (s *INSAHRS) GLoad() float64 {
	return s.gLoad
}

// GetState returns the state: the attitude E, the sensor quaternion F and the
// gyro zero-rate estimate D.
func (s *INSAHRS) GetState() *State {
	return &s.State
}

// GetLogMap returns the values logged for analysis.
func (s *INSAHRS) GetLogMap() map[string]interface{} {
	return s.logMap
}

func (s *INSAHRS) updateOutputs(m *Measurement) {
	f, w := s.f, s.w
	s.slipSkid += slowSmoothConst * (math.Atan2(-f[1], f[2]) - s.slipSkid)
	s.gLoad += slowSmoothConst * (f[2] - s.gLoad)
	s.turnRate += slowSmoothConst * (-(s.e31*w[0] + s.e32*w[1] + s.e33*w[2]) - s.turnRate)

	roll, pitch, heading := s.RollPitchHeading()
	p := s.logMap
	p["T"] = m.T
	p["Roll"] = roll / Deg
	p["Pitch"] = pitch / Deg
	p["Heading"] = heading / Deg
	p["dTilt"] = s.tiltSigma() / Deg
	p["VE"], p["VN"], p["VU"] = s.v[0], s.v[1], s.v[2]
	p["D1"], p["D2"], p["D3"] = s.D1, s.D2, s.D3
	p["NIS"] = s.nis
	p["Vib"] = math.Sqrt(s.vib)
	p["A1"], p["A2"], p["A3"] = m.A1, m.A2, m.A3
	p["B1"], p["B2"], p["B3"] = m.B1, m.B2, m.B3
	p["M1"], p["M2"], p["M3"] = m.M1, m.M2, m.M3
	p["W1"], p["W2"], p["W3"] = m.W1, m.W2, m.W3
	p["TW"] = m.TW
	p["WValid"] = 0.0
	if m.WValid {
		p["WValid"] = 1.0
	}
}
