//! Opt-in extension functions: called like built-ins, never shadowing them.

use sculta_core::primitives::make_box;
use sculta_core::Scene;
use sculta_lang::ext::{register_extension, ExtArgs, ExtVal, Extension};
use sculta_lang::{eval_script, Dialect};
use std::sync::Arc;

struct Toy;

impl Extension for Toy {
    fn names(&self) -> &[&'static str] {
        &["toy_block", "toy_tag", "box"]
    }

    fn call(&self, _scene: &mut Scene, name: &str, args: &ExtArgs) -> Result<ExtVal, String> {
        match name {
            "toy_block" => {
                let s = args
                    .get(0, &["s"])
                    .and_then(ExtVal::as_num)
                    .ok_or("need s")?;
                Ok(ExtVal::Mesh(Arc::new(make_box(s, s, s, args.op_id))))
            }
            "toy_tag" => {
                let who = args.name_of(0, &["part"]).ok_or("pass a named part")?;
                Ok(ExtVal::Str(format!("tagged:{who}")))
            }
            _ => Err("a built-in must win over an extension of the same name".into()),
        }
    }
}

fn run(src: &str) -> Result<Scene, String> {
    register_extension(Arc::new(Toy));
    let mut scene = Scene::new();
    eval_script(&mut scene, Dialect::Pipe, src)?;
    Ok(scene)
}

#[test]
fn extension_mesh_takes_placement_keywords() {
    let scene = run("a = toy_block(2, at=(10, 0, 0))\n").expect("eval");
    let bb = scene.get_part("a").expect("a").aabb();
    assert!((bb.center().x - 10.0).abs() < 1e-9);
    assert!((bb.size().x - 2.0).abs() < 1e-9);
}

#[test]
fn extension_sees_argument_names_and_returns_values() {
    let scene = run("a = box(1, 1, 1)\nt = toy_tag(a)\nn = len(t)\n").expect("eval");
    assert_eq!(scene.get_scalar("n"), Some("tagged:a".len() as f64));
}

#[test]
fn builtins_take_precedence() {
    run("b = box(1, 2, 3)\n").expect("the built-in box runs, not the extension");
}

#[test]
fn unknown_names_still_fail() {
    let e = run("x = toy_blok(1)\n").expect_err("error");
    assert!(e.contains("unknown function 'toy_blok'"), "{e}");
    assert!(
        e.contains("toy_block"),
        "hint should suggest the extension: {e}"
    );
}
