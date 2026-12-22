//! Dense linear solve for the small systems used by registration.

/// Solves `a * x = b` for a square dense system by Gaussian elimination with
/// partial pivoting, followed by iterative refinement to recover accuracy on
/// ill-conditioned systems. `a` holds `n` rows of `n` entries. `None` when
/// singular or the shapes disagree.
pub fn solve(a: &[Vec<f64>], b: &[f64]) -> Option<Vec<f64>> {
    let n = b.len();
    if a.len() != n || a.iter().any(|r| r.len() != n) {
        return None;
    }
    // LU factorization with partial pivoting; row swaps recorded in `perm`.
    let mut lu: Vec<Vec<f64>> = a.to_vec();
    let mut perm: Vec<usize> = (0..n).collect();
    for col in 0..n {
        let mut piv = col;
        for row in (col + 1)..n {
            if lu[row][col].abs() > lu[piv][col].abs() {
                piv = row;
            }
        }
        if lu[piv][col].abs() < 1e-18 {
            return None;
        }
        lu.swap(col, piv);
        perm.swap(col, piv);
        let d = lu[col][col];
        for row in (col + 1)..n {
            let f = lu[row][col] / d;
            lu[row][col] = f;
            if f == 0.0 {
                continue;
            }
            for k in (col + 1)..n {
                lu[row][k] -= f * lu[col][k];
            }
        }
    }
    // Forward/back substitution for a right-hand side, applying the row swaps.
    let solve_lu = |rhs: &[f64]| -> Vec<f64> {
        let mut y = vec![0.0; n];
        for i in 0..n {
            y[i] = rhs[perm[i]];
        }
        for i in 0..n {
            let mut s = y[i];
            for k in 0..i {
                s -= lu[i][k] * y[k];
            }
            y[i] = s;
        }
        for i in (0..n).rev() {
            let mut s = y[i];
            for k in (i + 1)..n {
                s -= lu[i][k] * y[k];
            }
            y[i] = s / lu[i][i];
        }
        y
    };
    let mut x = solve_lu(b);
    // Iterative refinement: correct the residual of the original system.
    for _ in 0..3 {
        let mut r = vec![0.0; n];
        for i in 0..n {
            let mut ax = 0.0;
            for j in 0..n {
                ax += a[i][j] * x[j];
            }
            r[i] = b[i] - ax;
        }
        let dx = solve_lu(&r);
        let mut max = 0.0f64;
        for i in 0..n {
            x[i] += dx[i];
            max = max.max(dx[i].abs());
        }
        if max < 1e-15 {
            break;
        }
    }
    Some(x)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn solves_dense_system() {
        // symmetric positive definite 6x6
        let n = 6;
        let mut a = vec![vec![0.0; n]; n];
        for i in 0..n {
            for j in 0..n {
                a[i][j] = if i == j { 4.0 } else { 1.0 / (1.0 + (i as f64 - j as f64).abs()) };
            }
        }
        let x_true = vec![1.0, -2.0, 3.0, 0.5, -1.5, 2.0];
        let b: Vec<f64> = a.iter().map(|r| r.iter().zip(&x_true).map(|(aij, xj)| aij * xj).sum()).collect();
        let x = solve(&a, &b).unwrap();
        for i in 0..n {
            assert!((x[i] - x_true[i]).abs() < 1e-9, "x[{i}] = {}", x[i]);
        }
    }

    #[test]
    fn singular_and_shape() {
        assert!(solve(&[vec![0.0, 0.0], vec![0.0, 0.0]], &[1.0, 1.0]).is_none());
        assert!(solve(&[vec![1.0]], &[1.0, 2.0]).is_none());
    }
}
