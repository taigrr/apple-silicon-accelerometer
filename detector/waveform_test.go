package detector

import (
	"math"
	"testing"
)

func TestProcessWaveformAlignment(t *testing.T) {
	detector := New()
	// Check startup, partial history, capacity, and wraparound.
	for sample := 0; sample < SampleRate*6; sample++ {
		phase := float64(sample) / 7
		detector.Process(0.02*math.Sin(phase), 0.03*math.Cos(phase), -1+0.01*math.Sin(2*phase), float64(sample)/SampleRate)
		magnitudes := detector.Waveform.Slice()
		vectors := detector.WaveformXYZ.Slice()
		if len(magnitudes) != len(vectors) {
			t.Fatalf("sample %d: magnitude history has %d entries, XYZ history has %d", sample, len(magnitudes), len(vectors))
		}
		for index, vector := range vectors {
			want := math.Sqrt(vector.X*vector.X + vector.Y*vector.Y + vector.Z*vector.Z)
			if math.Abs(magnitudes[index]-want) > 1e-12 {
				t.Fatalf("sample %d, history %d: magnitude = %g, XYZ norm = %g", sample, index, magnitudes[index], want)
			}
		}
	}
}
