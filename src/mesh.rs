use std::collections::HashMap;
use std::fs;
use std::path::{Path, PathBuf};
use std::sync::{Mutex, OnceLock};

use roxmltree::{Document, Node};

use crate::stl;

/// Sides of the axis-aligned bounding box before the URDF scale, for STL, OBJ
/// and COLLADA files. File units, except COLLADA, which is converted by `<unit meter>`. `None` for other formats or unreadable files.
pub fn extents(path: &Path) -> Option<[f64; 3]> {
    // Robot packages reuse one large COLLADA file across many URDF variants,
    // and W035 and W040 both ask for it, so parse each file once per run.
    static CACHE: OnceLock<Mutex<HashMap<PathBuf, Option<[f64; 3]>>>> = OnceLock::new();
    let cache = CACHE.get_or_init(Default::default);
    if let Some(e) = cache.lock().ok()?.get(path) {
        return *e;
    }
    let e = read_extents(path);
    cache.lock().ok()?.insert(path.to_path_buf(), e);
    e
}

fn read_extents(path: &Path) -> Option<[f64; 3]> {
    let ext = path.extension()?.to_str()?.to_ascii_lowercase();
    match ext.as_str() {
        "stl" => stl::extents(path),
        "obj" => bbox(obj_vertices(&fs::read_to_string(path).ok()?)),
        "dae" => dae_extents(&fs::read_to_string(path).ok()?),
        _ => None,
    }
}

/// Largest side of the bounding box, see [`extents`].
pub fn max_extent(path: &Path) -> Option<f64> {
    extents(path).map(|e| e.iter().cloned().fold(0.0, f64::max))
}

pub(crate) fn bbox(verts: impl IntoIterator<Item = [f64; 3]>) -> Option<[f64; 3]> {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    let mut any = false;
    for v in verts {
        any = true;
        for k in 0..3 {
            lo[k] = lo[k].min(v[k]);
            hi[k] = hi[k].max(v[k]);
        }
    }
    any.then(|| [hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]])
}

fn obj_vertices(text: &str) -> impl Iterator<Item = [f64; 3]> + '_ {
    text.lines().filter_map(|line| {
        let mut it = line.split_whitespace();
        if it.next() != Some("v") {
            return None;
        }
        let p: Vec<f64> = it.take(3).map(|s| s.parse().ok()).collect::<Option<_>>()?;
        (p.len() == 3 && p.iter().all(|x| x.is_finite())).then(|| [p[0], p[1], p[2]])
    })
}

fn dae_extents(text: &str) -> Option<[f64; 3]> {
    let doc = Document::parse(text).ok()?;
    let root = doc.root_element();
    // Node transforms would move or rotate the geometry; we only trust files
    // whose scene leaves the vertex data as is (translation is fine for a box size).
    if !root
        .descendants()
        .filter(|n| n.has_tag_name("library_visual_scenes"))
        .all(plain_scene)
    {
        return None;
    }
    let asset = root.children().find(|n| n.has_tag_name("asset"));
    let unit = asset
        .and_then(|a| a.children().find(|n| n.has_tag_name("unit")))
        .and_then(|u| u.attribute("meter"))
        .map_or(Some(1.0), |m| {
            m.parse::<f64>().ok().filter(|m| m.is_finite() && *m > 0.0)
        })?;
    let y_up = asset
        .and_then(|a| a.children().find(|n| n.has_tag_name("up_axis")))
        .and_then(|n| n.text())
        .is_some_and(|t| t.trim() == "Y_UP");

    let mut verts = Vec::new();
    for vs in root.descendants().filter(|n| n.has_tag_name("vertices")) {
        let Some(id) = vs
            .children()
            .find(|i| i.has_tag_name("input") && i.attribute("semantic") == Some("POSITION"))
            .and_then(|i| i.attribute("source"))
            .and_then(|s| s.strip_prefix('#'))
        else {
            continue;
        };
        let source = root
            .descendants()
            .find(|n| n.has_tag_name("source") && n.attribute("id") == Some(id))?;
        let floats: Vec<f64> = source
            .descendants()
            .find(|n| n.has_tag_name("float_array"))?
            .text()
            .unwrap_or("")
            .split_whitespace()
            .map(|s| s.parse().ok())
            .collect::<Option<_>>()?;
        verts.extend(
            floats
                .chunks_exact(3)
                .map(|c| [c[0] * unit, c[1] * unit, c[2] * unit]),
        );
    }
    let e = bbox(verts)?;
    // Loaders convert Y_UP files to Z up, so the file's Y side becomes Z.
    Some(if y_up { [e[0], e[2], e[1]] } else { e })
}

fn plain_scene(scenes: Node) -> bool {
    scenes.descendants().all(|n| match n.tag_name().name() {
        "scale" => floats_are(n, &[1.0, 1.0, 1.0]),
        "rotate" => {
            n.text()
                .and_then(|t| t.split_whitespace().nth(3))
                .and_then(|a| a.parse::<f64>().ok())
                == Some(0.0)
        }
        "matrix" => {
            let m: Vec<f64> = n
                .text()
                .unwrap_or("")
                .split_whitespace()
                .filter_map(|s| s.parse().ok())
                .collect();
            m.len() == 16
                && [0, 1, 2, 4, 5, 6, 8, 9, 10]
                    .iter()
                    .zip([1., 0., 0., 0., 1., 0., 0., 0., 1.])
                    .all(|(&i, v)| (m[i] - v).abs() < 1e-9)
        }
        "lookat" | "skew" => false,
        _ => true,
    })
}

fn floats_are(n: Node, want: &[f64]) -> bool {
    let v: Vec<f64> = n
        .text()
        .unwrap_or("")
        .split_whitespace()
        .filter_map(|s| s.parse().ok())
        .collect();
    v.len() == want.len() && v.iter().zip(want).all(|(a, b)| (a - b).abs() < 1e-9)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn obj_extent_ignores_normals_and_texcoords() {
        let obj = "# box\nv 0 0 0\nv 0.2 0.0 0.0 1.0\nvn 0 0 9\nvt 5 5\nv 0 0.1 -0.05\nf 1 2 3\n";
        assert_eq!(bbox(obj_vertices(obj)), Some([0.2, 0.1, 0.05]));
    }

    const DAE: &str = r##"<?xml version="1.0"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><unit meter="0.001" name="millimeter"/><up_axis>UP</up_axis></asset>
  <library_geometries><geometry id="g"><mesh>
    <source id="g-pos"><float_array id="g-pos-a" count="9">0 0 0 100 0 0 0 40 20</float_array></source>
    <source id="g-nrm"><float_array id="g-nrm-a" count="3">0 0 500</float_array></source>
    <vertices id="g-v"><input semantic="POSITION" source="#g-pos"/></vertices>
  </mesh></geometry></library_geometries>
  <library_visual_scenes><visual_scene id="s"><node><matrix>1 0 0 5 0 1 0 0 0 0 1 0 0 0 0 1</matrix><instance_geometry url="#g"/></node></visual_scene></library_visual_scenes>
</COLLADA>"##;

    #[test]
    fn dae_extent_uses_positions_and_unit() {
        let e = dae_extents(&DAE.replace("UP</up", "Z_UP</up")).unwrap();
        assert!(
            (e[0] - 0.1).abs() < 1e-12
                && (e[1] - 0.04).abs() < 1e-12
                && (e[2] - 0.02).abs() < 1e-12,
            "{e:?}"
        );
    }

    #[test]
    fn dae_y_up_swaps_y_and_z() {
        let e = dae_extents(&DAE.replace("UP</up", "Y_UP</up")).unwrap();
        assert!(
            (e[1] - 0.02).abs() < 1e-12 && (e[2] - 0.04).abs() < 1e-12,
            "{e:?}"
        );
    }

    #[test]
    fn dae_with_scaled_node_is_skipped() {
        let scaled = DAE.replace("<matrix>1 0 0 5", "<matrix>2 0 0 5");
        assert_eq!(dae_extents(&scaled), None);
    }
}
