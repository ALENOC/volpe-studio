//! ASC / XYZ point clouds as whitespace separated text (`x y z [nx ny nz]`).

use std::io::{BufRead, Write};

use crate::{IoError, Mesh};

/// Writes the vertices of `mesh` (faces are ignored), with normals and/or colors when present.
pub fn write<W: Write>(mesh: &Mesh, mut w: W) -> Result<(), IoError> {
    mesh.validate()?;
    for (i, p) in mesh.positions.iter().enumerate() {
        let n = mesh.normals.as_ref().map(|ns| ns[i]);
        let c = mesh.colors.as_ref().map(|cs| cs[i]);
        match (n, c) {
            (Some(n), Some(c)) => {
                writeln!(w, "{} {} {} {} {} {} {} {} {}", p[0], p[1], p[2], n[0], n[1], n[2], c[0], c[1], c[2])?
            }
            (Some(n), None) => writeln!(w, "{} {} {} {} {} {}", p[0], p[1], p[2], n[0], n[1], n[2])?,
            (None, Some(c)) => writeln!(w, "{} {} {} {} {} {}", p[0], p[1], p[2], c[0], c[1], c[2])?,
            (None, None) => writeln!(w, "{} {} {}", p[0], p[1], p[2])?,
        }
    }
    Ok(())
}

/// Reads points: 3 numbers per line (`x y z`), 6 numbers (`x y z nx ny nz` or `x y z r g b`),
/// or 9 numbers (`x y z nx ny nz r g b`). Lines that do not start with three numbers are skipped.
pub fn read<R: BufRead>(r: R) -> Result<Mesh, IoError> {
    let mut m = Mesh::default();
    let mut six_col: Vec<[f32; 3]> = Vec::new();
    let mut nine_normals: Vec<[f32; 3]> = Vec::new();
    let mut nine_colors: Vec<[u8; 3]> = Vec::new();
    let mut all_ge_6 = true;
    let mut all_ge_9 = true;
    for line in r.lines() {
        let line = line?;
        let vals: Vec<f32> = line
            .split(|c: char| c.is_whitespace() || c == ',' || c == ';')
            .filter(|s| !s.is_empty())
            .map_while(|s| s.parse::<f32>().ok())
            .collect();
        if vals.len() < 3 {
            continue;
        }
        m.positions.push([vals[0], vals[1], vals[2]]);
        if vals.len() >= 9 {
            let n = [vals[3], vals[4], vals[5]];
            let c = [vals[6], vals[7], vals[8]].map(|v| v.round().clamp(0.0, 255.0) as u8);
            six_col.push(n);
            nine_normals.push(n);
            nine_colors.push(c);
        } else if vals.len() >= 6 {
            all_ge_9 = false;
            six_col.push([vals[3], vals[4], vals[5]]);
        } else {
            all_ge_6 = false;
            all_ge_9 = false;
        }
    }
    if !m.positions.is_empty() && all_ge_9 {
        m.normals = Some(nine_normals);
        m.colors = Some(nine_colors);
    } else if !m.positions.is_empty() && all_ge_6 && !six_col.is_empty() {
        let looks_like_color = six_col.iter().flatten().all(|&v| v.is_finite() && (0.0..=255.0).contains(&v))
            && (six_col.iter().flatten().any(|&v| v > 1.01)
                || six_col.iter().all(|v| {
                    let len2 = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
                    (len2 - 1.0).abs() > 0.1
                }));
        if looks_like_color {
            m.colors = Some(
                six_col
                    .into_iter()
                    .map(|c| c.map(|v| v.round().clamp(0.0, 255.0) as u8))
                    .collect(),
            );
        } else {
            m.normals = Some(six_col);
        }
    }
    Ok(m)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sample_mesh;

    #[test]
    fn round_trip_with_and_without_normals() {
        let mut m = sample_mesh();
        m.faces.clear();
        m.colors = None;
        m.uvs = None;
        let mut buf = Vec::new();
        write(&m, &mut buf).unwrap();
        assert_eq!(read(&buf[..]).unwrap(), m);
        m.normals = None;
        let mut buf = Vec::new();
        write(&m, &mut buf).unwrap();
        assert_eq!(read(&buf[..]).unwrap(), m);
    }

    #[test]
    fn tolerant_reader() {
        let m = read("# header\n1,2,3\n4 5 6 0 0 1\nfoo\n".as_bytes()).unwrap();
        assert_eq!(m.positions, vec![[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]]);
        assert!(m.normals.is_none());
    }
}
