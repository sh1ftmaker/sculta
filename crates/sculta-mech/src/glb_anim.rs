//! Adds a keyframed glTF animation to a GLB that Sculta exported.
//!
//! Each moving part keeps the node and mesh Sculta wrote; its node gets translation and rotation
//! channels so the part's world placement at time t is `M(t) · W_rest`, where `M(t)` is the
//! part's rigid motion from the solver and `W_rest` its exported world transform.

use crate::rigid::{mat_to_quat, Mat3, Rigid};
use serde_json::{json, Value};

type M4 = [[f64; 4]; 4];

const I4: M4 = [
    [1.0, 0.0, 0.0, 0.0],
    [0.0, 1.0, 0.0, 0.0],
    [0.0, 0.0, 1.0, 0.0],
    [0.0, 0.0, 0.0, 1.0],
];

fn m4_mul(a: &M4, b: &M4) -> M4 {
    let mut o = [[0.0; 4]; 4];
    for (i, row) in o.iter_mut().enumerate() {
        for (j, cell) in row.iter_mut().enumerate() {
            *cell = (0..4).map(|k| a[i][k] * b[k][j]).sum();
        }
    }
    o
}

/// Inverse of an affine matrix (last row 0 0 0 1).
fn m4_inv_affine(m: &M4) -> Option<M4> {
    let a = [
        [m[0][0], m[0][1], m[0][2]],
        [m[1][0], m[1][1], m[1][2]],
        [m[2][0], m[2][1], m[2][2]],
    ];
    let det = a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1])
        - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
        + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    if det.abs() < 1e-300 {
        return None;
    }
    let inv = [
        [
            (a[1][1] * a[2][2] - a[1][2] * a[2][1]) / det,
            (a[0][2] * a[2][1] - a[0][1] * a[2][2]) / det,
            (a[0][1] * a[1][2] - a[0][2] * a[1][1]) / det,
        ],
        [
            (a[1][2] * a[2][0] - a[1][0] * a[2][2]) / det,
            (a[0][0] * a[2][2] - a[0][2] * a[2][0]) / det,
            (a[0][2] * a[1][0] - a[0][0] * a[1][2]) / det,
        ],
        [
            (a[1][0] * a[2][1] - a[1][1] * a[2][0]) / det,
            (a[0][1] * a[2][0] - a[0][0] * a[2][1]) / det,
            (a[0][0] * a[1][1] - a[0][1] * a[1][0]) / det,
        ],
    ];
    let t = [m[0][3], m[1][3], m[2][3]];
    let mut o = I4;
    for i in 0..3 {
        for j in 0..3 {
            o[i][j] = inv[i][j];
        }
        o[i][3] = -(inv[i][0] * t[0] + inv[i][1] * t[1] + inv[i][2] * t[2]);
    }
    Some(o)
}

fn arr(v: &Value, n: usize) -> Option<Vec<f64>> {
    let a = v.as_array()?;
    (a.len() == n).then(|| a.iter().map(|x| x.as_f64().unwrap_or(0.0)).collect())
}

fn node_local(node: &Value) -> M4 {
    if let Some(m) = node.get("matrix").and_then(|m| arr(m, 16)) {
        // glTF matrices are column-major.
        let mut o = [[0.0; 4]; 4];
        for c in 0..4 {
            for r in 0..4 {
                o[r][c] = m[c * 4 + r];
            }
        }
        return o;
    }
    let t = node
        .get("translation")
        .and_then(|v| arr(v, 3))
        .unwrap_or(vec![0.0; 3]);
    let q = node
        .get("rotation")
        .and_then(|v| arr(v, 4))
        .unwrap_or(vec![0.0, 0.0, 0.0, 1.0]);
    let s = node
        .get("scale")
        .and_then(|v| arr(v, 3))
        .unwrap_or(vec![1.0; 3]);
    let r = quat_to_mat(&[q[0], q[1], q[2], q[3]]);
    let mut o = I4;
    for i in 0..3 {
        for j in 0..3 {
            o[i][j] = r[i][j] * s[j];
        }
        o[i][3] = t[i];
    }
    o
}

fn quat_to_mat(q: &[f64; 4]) -> Mat3 {
    let [x, y, z, w] = *q;
    let n = (x * x + y * y + z * z + w * w).sqrt().max(1e-300);
    let (x, y, z, w) = (x / n, y / n, z / n, w / n);
    [
        [
            1.0 - 2.0 * (y * y + z * z),
            2.0 * (x * y - z * w),
            2.0 * (x * z + y * w),
        ],
        [
            2.0 * (x * y + z * w),
            1.0 - 2.0 * (x * x + z * z),
            2.0 * (y * z - x * w),
        ],
        [
            2.0 * (x * z - y * w),
            2.0 * (y * z + x * w),
            1.0 - 2.0 * (x * x + y * y),
        ],
    ]
}

/// Translation, rotation quaternion and scale of an affine matrix with positive scale.
fn decompose(m: &M4) -> ([f64; 3], [f64; 4], [f64; 3]) {
    let mut s = [0.0; 3];
    let mut r = [[0.0; 3]; 3];
    for j in 0..3 {
        s[j] = (m[0][j] * m[0][j] + m[1][j] * m[1][j] + m[2][j] * m[2][j])
            .sqrt()
            .max(1e-300);
        for i in 0..3 {
            r[i][j] = m[i][j] / s[j];
        }
    }
    ([m[0][3], m[1][3], m[2][3]], mat_to_quat(&r), s)
}

/// A Sculta-space rigid motion as a glTF-space matrix (Y-up, metres).
fn motion_gltf(x: &Rigid, yup: bool, mpu: f64) -> M4 {
    // S maps Sculta (x, y, z) to glTF (x, z, -y).
    let s: Mat3 = if yup {
        [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]]
    } else {
        [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    };
    let st = crate::rigid::transpose(&s);
    let r = crate::rigid::mat_mul(&crate::rigid::mat_mul(&s, &x.r), &st);
    let t = [x.t.x, x.t.y, x.t.z];
    let mut o = I4;
    for i in 0..3 {
        for j in 0..3 {
            o[i][j] = r[i][j];
        }
        o[i][3] = mpu * (s[i][0] * t[0] + s[i][1] * t[1] + s[i][2] * t[2]);
    }
    o
}

/// Animated tracks: node name and its motion at each key time.
pub struct Track<'a> {
    pub node: &'a str,
    pub motions: Vec<Rigid>,
}

/// Rewrite `glb` with one animation named `name` keyed at `times` (seconds).
pub fn add_animation(
    glb: &[u8],
    name: &str,
    times: &[f64],
    tracks: &[Track],
    yup: bool,
    mpu: f64,
) -> Result<Vec<u8>, String> {
    if glb.len() < 20 || &glb[0..4] != b"glTF" {
        return Err("not a GLB file".into());
    }
    let u32_at =
        |o: usize| u32::from_le_bytes([glb[o], glb[o + 1], glb[o + 2], glb[o + 3]]) as usize;
    let json_len = u32_at(12);
    if &glb[16..20] != b"JSON" || 20 + json_len > glb.len() {
        return Err("GLB has no JSON chunk".into());
    }
    let mut doc: Value =
        serde_json::from_slice(&glb[20..20 + json_len]).map_err(|e| e.to_string())?;
    let mut bin: Vec<u8> = Vec::new();
    let bin_at = 20 + json_len;
    if bin_at + 8 <= glb.len() && &glb[bin_at + 4..bin_at + 8] == b"BIN\0" {
        let n = u32_at(bin_at);
        bin.extend_from_slice(&glb[bin_at + 8..bin_at + 8 + n]);
    }
    let nodes = doc["nodes"].as_array().cloned().unwrap_or_default();
    let mut parent: Vec<Option<usize>> = vec![None; nodes.len()];
    for (i, n) in nodes.iter().enumerate() {
        if let Some(ch) = n.get("children").and_then(Value::as_array) {
            for c in ch.iter().filter_map(Value::as_u64) {
                if let Some(p) = parent.get_mut(c as usize) {
                    *p = Some(i);
                }
            }
        }
    }
    let world = |i: usize| -> M4 {
        let mut chain = vec![i];
        let mut cur = i;
        while let Some(p) = parent[cur] {
            chain.push(p);
            cur = p;
            if chain.len() > nodes.len() {
                break;
            }
        }
        chain
            .iter()
            .rev()
            .fold(I4, |acc, &k| m4_mul(&acc, &node_local(&nodes[k])))
    };

    let align4 = |b: &mut Vec<u8>| {
        while b.len() % 4 != 0 {
            b.push(0);
        }
    };
    let mut views = doc["bufferViews"].as_array().cloned().unwrap_or_default();
    let mut accessors = doc["accessors"].as_array().cloned().unwrap_or_default();
    let mut push_floats = |bin: &mut Vec<u8>, data: &[f32], ty: &str, minmax: bool| -> usize {
        align4(bin);
        let off = bin.len();
        for x in data {
            bin.extend_from_slice(&x.to_le_bytes());
        }
        views.push(json!({"buffer": 0, "byteOffset": off, "byteLength": data.len() * 4}));
        let comps = match ty {
            "VEC3" => 3,
            "VEC4" => 4,
            _ => 1,
        };
        let mut acc = json!({
            "bufferView": views.len() - 1,
            "componentType": 5126,
            "count": data.len() / comps,
            "type": ty,
        });
        if minmax {
            let lo = data.iter().copied().fold(f32::INFINITY, f32::min);
            let hi = data.iter().copied().fold(f32::NEG_INFINITY, f32::max);
            acc["min"] = json!([lo]);
            acc["max"] = json!([hi]);
        }
        accessors.push(acc);
        accessors.len() - 1
    };
    let time_data: Vec<f32> = times.iter().map(|t| *t as f32).collect();
    let time_acc = push_floats(&mut bin, &time_data, "SCALAR", true);
    let mut samplers = Vec::new();
    let mut channels = Vec::new();
    let mut nodes_out = nodes.clone();
    for tr in tracks {
        let Some(ni) = nodes
            .iter()
            .position(|n| {
                n.get("name").and_then(Value::as_str) == Some(tr.node) && n.get("mesh").is_some()
            })
            .or_else(|| {
                nodes
                    .iter()
                    .position(|n| n.get("name").and_then(Value::as_str) == Some(tr.node))
            })
        else {
            return Err(format!("GLB has no node named '{}'", tr.node));
        };
        if tr.motions.len() != times.len() {
            return Err("track and time counts differ".into());
        }
        let w_rest = world(ni);
        let p_world = parent[ni].map(world).unwrap_or(I4);
        let p_inv = m4_inv_affine(&p_world).ok_or("a parent node has a singular transform")?;
        let mut tdata = Vec::with_capacity(times.len() * 3);
        let mut rdata: Vec<f32> = Vec::with_capacity(times.len() * 4);
        let mut prev_q: Option<[f64; 4]> = None;
        let mut rest_scale = [1.0; 3];
        for m in &tr.motions {
            let local = m4_mul(&p_inv, &m4_mul(&motion_gltf(m, yup, mpu), &w_rest));
            let (t, mut q, s) = decompose(&local);
            rest_scale = s;
            if let Some(p) = prev_q {
                if p[0] * q[0] + p[1] * q[1] + p[2] * q[2] + p[3] * q[3] < 0.0 {
                    q = [-q[0], -q[1], -q[2], -q[3]];
                }
            }
            prev_q = Some(q);
            tdata.extend(t.iter().map(|x| *x as f32));
            rdata.extend(q.iter().map(|x| *x as f32));
        }
        // Channels need TRS nodes.
        let node = &mut nodes_out[ni];
        if node.get("matrix").is_some() {
            let (t, q, s) = decompose(&node_local(&nodes[ni]));
            node.as_object_mut().map(|o| o.remove("matrix"));
            node["translation"] = json!(t);
            node["rotation"] = json!(q);
            node["scale"] = json!(s);
        } else if (rest_scale[0] - 1.0).abs() > 1e-6
            || (rest_scale[1] - 1.0).abs() > 1e-6
            || (rest_scale[2] - 1.0).abs() > 1e-6
        {
            node["scale"] = json!(rest_scale);
        }
        let ta = push_floats(&mut bin, &tdata, "VEC3", false);
        let ra = push_floats(&mut bin, &rdata, "VEC4", false);
        samplers.push(json!({"input": time_acc, "output": ta, "interpolation": "LINEAR"}));
        channels.push(
            json!({"sampler": samplers.len() - 1, "target": {"node": ni, "path": "translation"}}),
        );
        samplers.push(json!({"input": time_acc, "output": ra, "interpolation": "LINEAR"}));
        channels.push(
            json!({"sampler": samplers.len() - 1, "target": {"node": ni, "path": "rotation"}}),
        );
    }
    align4(&mut bin);
    doc["nodes"] = Value::Array(nodes_out);
    doc["bufferViews"] = Value::Array(views);
    doc["accessors"] = Value::Array(accessors);
    let buffers = doc["buffers"].as_array_mut();
    match buffers {
        Some(b) if !b.is_empty() => b[0]["byteLength"] = json!(bin.len()),
        _ => doc["buffers"] = json!([{"byteLength": bin.len()}]),
    }
    let anim = json!({"name": name, "samplers": samplers, "channels": channels});
    match doc["animations"].as_array_mut() {
        Some(a) => a.push(anim),
        None => doc["animations"] = json!([anim]),
    }
    let mut js = serde_json::to_vec(&doc).map_err(|e| e.to_string())?;
    while js.len() % 4 != 0 {
        js.push(b' ');
    }
    let total = 12 + 8 + js.len() + 8 + bin.len();
    let mut out = Vec::with_capacity(total);
    out.extend_from_slice(b"glTF");
    out.extend_from_slice(&2u32.to_le_bytes());
    out.extend_from_slice(&(total as u32).to_le_bytes());
    out.extend_from_slice(&(js.len() as u32).to_le_bytes());
    out.extend_from_slice(b"JSON");
    out.extend_from_slice(&js);
    out.extend_from_slice(&(bin.len() as u32).to_le_bytes());
    out.extend_from_slice(b"BIN\0");
    out.extend_from_slice(&bin);
    Ok(out)
}

/// The JSON chunk of a GLB, for tests and inspection.
pub fn glb_json(glb: &[u8]) -> Option<Value> {
    if glb.len() < 20 || &glb[0..4] != b"glTF" {
        return None;
    }
    let n = u32::from_le_bytes([glb[12], glb[13], glb[14], glb[15]]) as usize;
    serde_json::from_slice(&glb[20..20 + n]).ok()
}
