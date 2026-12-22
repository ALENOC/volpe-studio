//! Objects taken out of memory: their geometry waits in a private file and the
//! object stays in the list.

use std::fs::File;
use std::io::{self, BufReader, BufWriter, Read, Write};
use std::os::unix::fs::{DirBuilderExt, OpenOptionsExt};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use volpe_geom::cloud::PointCloud;
use volpe_io::Mesh;
use volpe_mesh::project::ObjectData;

use crate::raster::render::Texture;

const MAGIC: &[u8; 8] = b"VOLPEOB1";

/// Geometry on disk. The file goes away with the last reference to it.
#[derive(Debug)]
pub struct Parked {
    path: PathBuf,
    /// Triangles, or points for a cloud.
    pub count: usize,
}

impl Drop for Parked {
    fn drop(&mut self) {
        let _ = std::fs::remove_file(&self.path);
    }
}

fn folder() -> PathBuf {
    let absolute = |name: &str| std::env::var_os(name).map(PathBuf::from).filter(|p| p.is_absolute());
    absolute("XDG_CACHE_HOME").or_else(|| absolute("HOME").map(|h| h.join(".cache")))
        .unwrap_or_else(std::env::temp_dir).join("volpe-studio").join("unloaded")
}

/// Deletes files left by sessions that no longer run.
fn sweep(folder: &Path) {
    for item in std::fs::read_dir(folder).into_iter().flatten().flatten() {
        let name = item.file_name();
        let owner = name.to_str().and_then(|n| n.strip_suffix(".object")?.split_once('-')?.0.parse::<u32>().ok());
        if owner.is_some_and(|pid| !Path::new("/proc").join(pid.to_string()).exists()) {
            let _ = std::fs::remove_file(item.path());
        }
    }
}

trait Number: Copy + Default {
    fn put(self, out: &mut Vec<u8>);
    fn get(bytes: &[u8]) -> Self;
    const SIZE: usize;
}

macro_rules! numbers {
    ($($t:ty),*) => {$(impl Number for $t {
        fn put(self, out: &mut Vec<u8>) { out.extend(self.to_le_bytes()); }
        fn get(bytes: &[u8]) -> Self { Self::from_le_bytes(bytes.try_into().unwrap()) }
        const SIZE: usize = std::mem::size_of::<$t>();
    })*};
}
numbers!(u8, u32, f32);

fn write_rows<T: Number, const N: usize>(out: &mut impl Write, rows: Option<&[[T; N]]>) -> io::Result<()> {
    out.write_all(&rows.map_or(u64::MAX, |r| r.len() as u64).to_le_bytes())?;
    let mut bytes = Vec::new();
    for part in rows.unwrap_or_default().chunks(16_384) {
        bytes.clear();
        part.iter().flatten().for_each(|v| v.put(&mut bytes));
        out.write_all(&bytes)?;
    }
    Ok(())
}

fn read_rows<T: Number, const N: usize>(from: &mut impl Read) -> io::Result<Option<Vec<[T; N]>>> {
    let mut head = [0; 8];
    from.read_exact(&mut head)?;
    let count = u64::from_le_bytes(head);
    if count == u64::MAX {
        return Ok(None);
    }
    let mut out = Vec::new();
    let mut bytes = Vec::new();
    let mut left = count as usize;
    while left > 0 {
        let rows = left.min(16_384);
        bytes.resize(rows * N * T::SIZE, 0);
        from.read_exact(&mut bytes)?;
        out.extend(bytes.chunks_exact(N * T::SIZE).map(|row| std::array::from_fn(|i| T::get(&row[i * T::SIZE..][..T::SIZE]))));
        left -= rows;
    }
    Ok(Some(out))
}

/// Writes geometry and texture to a new private file.
pub fn store(data: &ObjectData, texture: Option<&Texture>) -> Result<Parked, String> {
    static NEXT: AtomicU64 = AtomicU64::new(0);
    let folder = folder();
    let id = NEXT.fetch_add(1, Ordering::Relaxed);
    let path = folder.join(format!("{}-{id}.object", std::process::id()));
    let count = match data {
        ObjectData::Mesh(m) if !m.faces.is_empty() => m.faces.len(),
        ObjectData::Mesh(m) => m.positions.len(),
        ObjectData::Cloud(c) => c.points.len(),
    };
    let run = || -> io::Result<Parked> {
        std::fs::DirBuilder::new().recursive(true).mode(0o700).create(&folder)?;
        if id == 0 {
            sweep(&folder);
        }
        let file = std::fs::OpenOptions::new().write(true).create_new(true).mode(0o600).open(&path)?;
        // From here on an error removes the file.
        let parked = Parked { path: path.clone(), count };
        let mut out = BufWriter::new(file);
        out.write_all(MAGIC)?;
        match data {
            ObjectData::Mesh(m) => {
                out.write_all(&[0])?;
                write_rows(&mut out, Some(&m.positions))?;
                write_rows(&mut out, m.normals.as_deref())?;
                write_rows(&mut out, m.colors.as_deref())?;
                write_rows(&mut out, m.uvs.as_deref())?;
                write_rows(&mut out, Some(&m.faces))?;
            }
            ObjectData::Cloud(c) => {
                out.write_all(&[1])?;
                write_rows(&mut out, Some(&c.points))?;
                write_rows(&mut out, Some(&c.normals))?;
                write_rows(&mut out, Some(&c.colors))?;
            }
        }
        let size = texture.map_or([0; 2], |t| [t.width as u32, t.height as u32]);
        write_rows(&mut out, Some(&[size]))?;
        write_rows(&mut out, texture.map(|t| &t.pixels[..]))?;
        out.flush()?;
        Ok(parked)
    };
    run().map_err(|e| format!("{}: {e}", path.display()))
}

/// Reads back what `store` wrote.
pub fn load(parked: &Parked) -> Result<(ObjectData, Option<Texture>), String> {
    let run = || -> io::Result<_> {
        let mut from = BufReader::new(File::open(&parked.path)?);
        let mut head = [0; 9];
        from.read_exact(&mut head)?;
        if &head[..8] != MAGIC {
            return Err(io::Error::new(io::ErrorKind::InvalidData, "not an unloaded object"));
        }
        let data = if head[8] == 0 {
            ObjectData::Mesh(Mesh {
                positions: read_rows(&mut from)?.unwrap_or_default(),
                normals: read_rows(&mut from)?,
                colors: read_rows(&mut from)?,
                uvs: read_rows(&mut from)?,
                faces: read_rows(&mut from)?.unwrap_or_default(),
            })
        } else {
            ObjectData::Cloud(PointCloud {
                points: read_rows(&mut from)?.unwrap_or_default(),
                normals: read_rows(&mut from)?.unwrap_or_default(),
                colors: read_rows(&mut from)?.unwrap_or_default(),
            })
        };
        let size: Vec<[u32; 2]> = read_rows(&mut from)?.unwrap_or_default();
        let pixels = read_rows(&mut from)?;
        let texture = pixels.zip(size.first()).map(|(pixels, size)| Texture { width: size[0] as usize, height: size[1] as usize, pixels });
        Ok((data, texture))
    };
    run().map_err(|e| format!("{}: {e}", parked.path.display()))
}
