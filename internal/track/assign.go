package track

// linearAssignment matches rows to columns at minimum total cost, leaving a row or column
// unmatched when that is cheaper: a pair is only matched if its cost is below limit. This
// is what ByteTrack gets from lap.lapjv(cost, extend_cost=True, cost_limit=limit): the
// matrix is padded to (n+m)×(n+m) with limit/2 for "unmatched" on each side, so a real
// match is taken only when it costs less than leaving both ends unmatched (limit).
//
// cost is n×m; m is passed explicitly because with no rows the matrix can't tell it.
func linearAssignment(cost [][]float64, m int, limit float64) (matches [][2]int, uRows, uCols []int) {
	n := len(cost)
	if n == 0 || m == 0 {
		for i := range n {
			uRows = append(uRows, i)
		}
		for j := range m {
			uCols = append(uCols, j)
		}
		return nil, uRows, uCols
	}
	const never = 1e9
	size := n + m
	a := make([][]float64, size)
	for i := range a {
		a[i] = make([]float64, size)
		for j := range a[i] {
			switch {
			case i < n && j < m:
				if c := cost[i][j]; c < limit {
					a[i][j] = c
				} else {
					a[i][j] = never
				}
			case i < n || j < m:
				a[i][j] = limit / 2
			}
		}
	}
	col := hungarian(a)
	usedCol := make([]bool, m)
	for i := range n {
		if j := col[i]; j < m && cost[i][j] < limit {
			matches = append(matches, [2]int{i, j})
			usedCol[j] = true
		} else {
			uRows = append(uRows, i)
		}
	}
	for j := range m {
		if !usedCol[j] {
			uCols = append(uCols, j)
		}
	}
	return matches, uRows, uCols
}

// hungarian solves the square assignment problem (Kuhn–Munkres with potentials, O(n³)).
// It returns, for each row, the column assigned to it.
func hungarian(a [][]float64) []int {
	n := len(a)
	const inf = 1e18
	u := make([]float64, n+1)
	v := make([]float64, n+1)
	p := make([]int, n+1)   // p[j]: row matched to column j (1-based, 0 = none)
	way := make([]int, n+1) // previous column on the augmenting path
	minv := make([]float64, n+1)
	used := make([]bool, n+1)
	for i := 1; i <= n; i++ {
		p[0] = i
		j0 := 0
		for j := range minv {
			minv[j] = inf
			used[j] = false
		}
		for {
			used[j0] = true
			i0, delta, j1 := p[j0], inf, 0
			for j := 1; j <= n; j++ {
				if used[j] {
					continue
				}
				if cur := a[i0-1][j-1] - u[i0] - v[j]; cur < minv[j] {
					minv[j] = cur
					way[j] = j0
				}
				if minv[j] < delta {
					delta = minv[j]
					j1 = j
				}
			}
			for j := range n + 1 {
				if used[j] {
					u[p[j]] += delta
					v[j] -= delta
				} else {
					minv[j] -= delta
				}
			}
			j0 = j1
			if p[j0] == 0 {
				break
			}
		}
		for j0 != 0 {
			j1 := way[j0]
			p[j0] = p[j1]
			j0 = j1
		}
	}
	col := make([]int, n)
	for j := 1; j <= n; j++ {
		if p[j] != 0 {
			col[p[j]-1] = j - 1
		}
	}
	return col
}
