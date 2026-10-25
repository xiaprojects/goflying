package ahrs

import (
	"math"
	"math/rand"
	"testing"

	"github.com/skelterjohn/go.matrix"
)

// aeroFigure is an aerobatic figure flown from straight and level north.
type aeroFigure struct {
	name string
	dur  float64 // s
	// euler gives the attitude (deg) at x, 0 to 1, through the figure.
	euler func(x float64) (roll, pitch, heading float64)
	// gpsLost reports whether the GPS has no fix at x; nil: never.
	gpsLost func(x float64) bool
}

// smoothStep goes from 0 to 1 with zero rate at both ends; its peak rate is
// twice the mean.
func smoothStep(x float64) float64 { return x - math.Sin(2*math.Pi*x)/(2*math.Pi) }

var aeroFigures = []aeroFigure{
	{name: "aileron roll right", dur: 4, euler: func(x float64) (float64, float64, float64) {
		return 360 * smoothStep(x), 0, 0
	}},
	{name: "aileron roll left", dur: 4, euler: func(x float64) (float64, float64, float64) {
		return -360 * smoothStep(x), 0, 0
	}},
	{name: "loop", dur: 12, euler: func(x float64) (float64, float64, float64) {
		return 0, 360 * smoothStep(x), 0
	}},
	// Half roll, 20 s inverted, half roll out; I-RVDX loses its fix inverted.
	{name: "20 s inverted, no GPS", dur: 24, euler: func(x float64) (float64, float64, float64) {
		switch t := 24 * x; {
		case t < 2:
			return 180 * smoothStep(t/2), 0, 0
		case t < 22:
			return 180, 0, 0
		default:
			return 180 + 180*smoothStep((t-22)/2), 0, 0
		}
	}, gpsLost: func(x float64) bool { return x > 2.0/24 && x < 22.0/24 }},
	// Pull to the vertical, hold it, push back to level.
	{name: "vertical line", dur: 14, euler: func(x float64) (float64, float64, float64) {
		switch t := 14 * x; {
		case t < 4:
			return 0, 90 * smoothStep(t/4), 0
		case t < 10:
			return 0, 90, 0
		default:
			return 0, 90 - 90*smoothStep((t-10)/4), 0
		}
	}},
}

// aeroSensors are sensor errors the filter is not told about.
type aeroSensors struct {
	name      string
	gyroScale float64 // factor on the true rate
	gyroBias  float64 // deg/s on each axis, beyond the calibration
	magZScale float64 // factor on the chip's vertical magnetometer axis
}

var aeroSensorCases = []aeroSensors{
	{"ideal sensors", 1, 0, 1},
	{"gyro scale +3%", 1.03, 0, 1},
	{"gyro bias 0.5 deg/s", 1, 0.5, 1},
	{"mag Z scale +10%", 1, 0, 1.1},
}

const (
	aeroRate    = 20.0  // Hz, the daemon's AHRS loop
	aeroFixes   = 4     // a GPS fix every 4th sample, 5 Hz
	aeroLead    = 40.0  // s straight and level before the figure
	aeroTrail   = 30.0  // s straight and level after it
	aeroSpeed   = 120.0 // kt
	aeroField   = 46.3  // uT, central Italy
	aeroDip     = 62.1  // deg
	aeroGyroSD  = 0.3   // deg/s
	aeroAccelSD = 0.01  // g
	aeroMagSD   = 0.5   // uT
	aeroGPSSD   = 0.5   // kt
	aeroWrong   = 5.0   // deg: an attitude this far off must not be Valid
)

// aeroTruth is the aircraft flying fig from t0, as a filter state, so that
// PredictMeasurement gives the sensor readings that go with it.
func aeroTruth(fig aeroFigure, t0, t float64) (s KalmanState) {
	at := func(t float64) (e [4]float64) {
		var r, p, h float64
		if t > t0 {
			r, p, h = fig.euler(math.Min((t-t0)/fig.dur, 1))
		}
		e[0], e[1], e[2], e[3] = ToQuaternion(r*Deg, p*Deg, h*Deg)
		return
	}
	const dt = 1e-5
	e, z := at(t), at(t+dt)
	if e[0]*z[0]+e[1]*z[1]+e[2]*z[2]+e[3]*z[3] < 0 {
		z = [4]float64{-z[0], -z[1], -z[2], -z[3]}
	}
	var d [4]float64
	for i := range d {
		d[i] = (z[i] - e[i]) / dt
	}
	s.E0, s.E1, s.E2, s.E3 = e[0], e[1], e[2], e[3]
	// The rate that Predict turns into this motion: it propagates
	// dE/dt = Deg/2 J(E) H, and J's columns are orthonormal.
	s.H1 = 2 / Deg * (-e[1]*d[0] + e[0]*d[1] - e[3]*d[2] + e[2]*d[3])
	s.H2 = 2 / Deg * (-e[2]*d[0] + e[3]*d[1] + e[0]*d[2] - e[1]*d[3])
	s.H3 = 2 / Deg * (-e[3]*d[0] - e[2]*d[1] + e[1]*d[2] + e[0]*d[3])
	s.U1 = aeroSpeed
	s.N2, s.N3 = aeroField*math.Cos(aeroDip*Deg), -aeroField*math.Sin(aeroDip*Deg)
	s.F0 = 1
	s.T = t
	s.normalize()
	return
}

// aeroResult is how KalmanAHRS flew a figure: tilt errors (deg, the angle
// between the true and the estimated up) and the time it called a wrong
// attitude valid.
type aeroResult struct {
	before     float64 // worst in the 10 s before the figure
	worst      float64 // worst from the start of the figure on
	after      float64 // worst from 5 s after the figure on
	validWrong float64 // s Valid while more than aeroWrong off
	// Heading errors (deg) in the straight and level flight around the figure.
	hdgBefore, hdgAfter float64
}

// flyAerobatic flies fig at 20 Hz through a KalmanAHRS set up as the daemon
// sets it up (I-RVDX-like calibrations aside: chip aligned, C at 1 g), with
// cfg on top, the sensors reading with sens's errors.
func flyAerobatic(fig aeroFigure, sens aeroSensors, cfg map[string]float64) aeroResult {
	k := NewKalmanAHRS()
	c, d, q := [3]float64{0, 0, 1}, [3]float64{0, 0, 0}, [4]float64{1, 0, 0, 0}
	k.SetCalibrations(&c, &d)
	k.SetSensorQuaternion(&q)
	k.SetConfig(map[string]float64{"MagField": aeroField, "MagDip": aeroDip, "MagBiasSigma": 3})
	k.SetConfig(cfg)
	return flyAerobaticEngine(fig, sens, k)
}

// flyAerobaticEngine flies fig through engine k, set up for a chip aligned
// with the aircraft and C at 1 g.
func flyAerobaticEngine(fig aeroFigure, sens aeroSensors, k AHRSProvider) (r aeroResult) {
	rng := rand.New(rand.NewSource(1))
	m := NewMeasurement()
	n := func(sd float64) float64 { return sd * rng.NormFloat64() }

	const t0 = 1000.0
	start, end := t0+aeroLead, t0+aeroLead+fig.dur
	var w [3]float64
	for i := 0; ; i++ {
		t := t0 + float64(i)/aeroRate
		if t > end+aeroTrail {
			break
		}
		tr := aeroTruth(fig, start, t)
		p := tr.PredictMeasurement()
		m.T = t
		m.SValid = true
		// The drivers report the reaction to gravity, +1 g up: the
		// opposite sign to the filter's model.
		m.A1, m.A2, m.A3 = -p.A1+n(aeroAccelSD), -p.A2+n(aeroAccelSD), -p.A3+n(aeroAccelSD)
		g := sens.gyroScale
		m.B1 = g*p.B1 + sens.gyroBias + n(aeroGyroSD)
		m.B2 = g*p.B2 + sens.gyroBias + n(aeroGyroSD)
		m.B3 = g*p.B3 + sens.gyroBias + n(aeroGyroSD)
		m.MValid = true
		m.M1, m.M2, m.M3 = p.M1+n(aeroMagSD), p.M2+n(aeroMagSD), sens.magZScale*p.M3+n(aeroMagSD)
		lost := fig.gpsLost != nil && t > start && t < end && fig.gpsLost((t-start)/fig.dur)
		if i%aeroFixes == 0 && !lost {
			w = [3]float64{p.W1 + n(aeroGPSSD), p.W2 + n(aeroGPSSD), p.W3 + n(aeroGPSSD)}
			m.TW = t
		}
		m.WValid = !lost
		m.W1, m.W2, m.W3 = w[0], w[1], w[2]
		k.Compute(m)

		est := k.GetState()
		ke := QuaternionToRotationMatrix(est.E0, est.E1, est.E2, est.E3)
		dot := tr.e31*ke[2][0] + tr.e32*ke[2][1] + tr.e33*ke[2][2]
		e := math.Acos(math.Max(-1, math.Min(1, dot))) / Deg
		_, _, hdg := k.RollPitchHeading()
		eh := math.Abs(math.Remainder(hdg/Deg, 360)) // the truth flies north
		switch {
		case t < start-10:
		case t < start:
			r.before = math.Max(r.before, e)
			r.hdgBefore = math.Max(r.hdgBefore, eh)
		default:
			r.worst = math.Max(r.worst, e)
			if t >= end+5 {
				r.after = math.Max(r.after, e)
				r.hdgAfter = math.Max(r.hdgAfter, eh)
			}
			if e > aeroWrong && k.Valid() {
				r.validWrong += 1 / aeroRate
			}
		}
	}
	return r
}

// TestAeroTruthPropagates checks the test's own truth: its rate, run through
// the filter's Predict, moves the attitude the way the figure does.
func TestAeroTruthPropagates(t *testing.T) {
	for _, fig := range aeroFigures {
		x := aeroTruth(fig, 0, 0.3*fig.dur)
		x.M, x.N = matrix.Zeros(32, 32), matrix.Zeros(32, 32)
		for i := 0; i < 1000; i++ {
			x.Predict(x.T + 0.001)
			h := aeroTruth(fig, 0, x.T)
			x.H1, x.H2, x.H3 = h.H1, h.H2, h.H3
		}
		y := aeroTruth(fig, 0, 0.3*fig.dur+1)
		if d := math.Abs(x.E0*y.E0 + x.E1*y.E1 + x.E2*y.E2 + x.E3*y.E3); d < 0.99999 {
			t.Errorf("%s: the truth's rate does not propagate to its attitude: |dot| %.6f", fig.name, d)
		}
	}
}

// TestKalmanAHRSThroughAerobaticFigures flies rolls, a loop, an inverted pass
// without GPS and a vertical line at the daemon's 20 Hz, with ideal sensors and
// with errors the filter is not told about.  Through every figure the attitude
// stays within aeroWorst of the truth, is back within aeroBack of its accuracy
// before the figure from 5 s after it, and is Valid while more than aeroWrong
// off for no longer than aeroValidWrong.
//
// Measured with the defaults (GyroSigma 0.3, MagSigma 4, AngleOfAttackSigma
// 10): worst 4.4 deg with ideal sensors (the vertical line: with the nose up
// only the magnetometer holds the roll about it), 5.8 deg in the loop with the
// magnetometer's vertical axis 10% off, which with the inverted pass is the
// only case Valid while wrong, for 0.8 and 0.6 s; back within 1.0 deg.  These
// figures fly straight down the nose, so the angle of attack the filter now
// allows only costs here; main/sensors_test.go in roastbeef flies them with
// one.  The filter as written, all three settings 0, is logged alongside: 14
// deg behind an aileron roll, 18 deg behind the half roll to inverted, Valid
// for 3 s while that far off, and with the magnetometer error 21 deg and Valid
// for 52 s after the inverted pass.
func TestKalmanAHRSThroughAerobaticFigures(t *testing.T) {
	const (
		aeroWorst      = 7.0 // deg
		aeroBack       = 1.5 // deg
		aeroValidWrong = 1.0 // s
	)
	for _, fig := range aeroFigures {
		for _, sens := range aeroSensorCases {
			fig, sens := fig, sens
			t.Run(fig.name+", "+sens.name, func(t *testing.T) {
				t.Parallel()
				r := flyAerobatic(fig, sens, nil)
				t.Logf("tuned:      before %4.1f  worst %5.1f  after %4.1f deg, valid while wrong %4.1f s",
					r.before, r.worst, r.after, r.validWrong)
				if sens.name == aeroSensorCases[0].name {
					u := flyAerobatic(fig, sens, map[string]float64{"GyroSigma": 0, "MagSigma": 0, "AngleOfAttackSigma": 0})
					t.Logf("as written: before %4.1f  worst %5.1f  after %4.1f deg, valid while wrong %4.1f s",
						u.before, u.worst, u.after, u.validWrong)
				}
				if r.worst > aeroWorst {
					t.Errorf("attitude off by up to %.1f deg through the figure, want at most %.1f", r.worst, aeroWorst)
				}
				if r.after > r.before+aeroBack {
					t.Errorf("attitude off by %.1f deg from 5 s after the figure, %.1f before it", r.after, r.before)
				}
				if r.validWrong > aeroValidWrong {
					t.Errorf("Valid for %.2f s while more than %.0f deg off, want at most %.1f", r.validWrong, aeroWrong, aeroValidWrong)
				}
			})
		}
	}
}
