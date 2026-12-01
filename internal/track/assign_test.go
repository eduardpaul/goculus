package track

import "testing"

func TestLinearAssignment(t *testing.T) {
	// No rows (no tracks yet): every column is left over.
	if _, _, uc := linearAssignment(nil, 2, 0.8); len(uc) != 2 {
		t.Fatalf("empty rows: uc %v", uc)
	}
	cost := [][]float64{
		{0.1, 0.9, 0.9},
		{0.9, 0.9, 0.2},
	}
	m, ur, uc := linearAssignment(cost, 3, 0.8)
	if len(m) != 2 || m[0] != [2]int{0, 0} || m[1] != [2]int{1, 2} || len(ur) != 0 || len(uc) != 1 || uc[0] != 1 {
		t.Fatalf("m %v ur %v uc %v", m, ur, uc)
	}
	// Every pair above the limit: nothing matches.
	m, ur, uc = linearAssignment([][]float64{{0.9}}, 1, 0.8)
	if len(m) != 0 || len(ur) != 1 || len(uc) != 1 {
		t.Fatalf("m %v ur %v uc %v", m, ur, uc)
	}
	// Global optimum, not greedy: greedy takes (0,0)=0.1 and leaves (1,1)=0.75; best is 0.3+0.3.
	m, _, _ = linearAssignment([][]float64{{0.1, 0.3}, {0.3, 0.75}}, 2, 0.8)
	if len(m) != 2 || m[0] != [2]int{0, 1} || m[1] != [2]int{1, 0} {
		t.Fatalf("not optimal: %v", m)
	}
}
