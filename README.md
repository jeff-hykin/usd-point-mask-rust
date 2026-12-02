# usd-point-mask

Cut or label a robot's own body in point clouds. The body is the collision shapes (Cube, Cylinder, Capsule,
Sphere) of each UsdPhysics rigid body in the robot's USD, posed by its physics joints at a joint state, in the
cloud's frame. A point inside a shape, or within `padding_m` of one, is on the body. Built to run on every lidar
sweep: no allocation per point, one pass over the cloud, whole links rejected by their bounding box first.

Two modes, each returning a new cloud that keeps every field and byte of the input (x/y/z may be float32 or
float64, either endianness, at any offset):

- `Mode::Filter`: only the points off the body, as an unorganized cloud (height 1).
- `Mode::Label`: every point, plus one appended field at the old `point_step` holding the label: `k` means the point
  is on `label_names[k - 1]` (the first such link when shapes overlap), `0` means off the body.

The label field's name is JSON, `["enum",["<link path 1>","<link path 2>",...]]`, listing the rigid bodies' full
prim paths in USD traversal order. Its datatype is the smallest of UINT8, UINT16 or UINT32 that holds them.

```rust
use usd_point_mask::{mask_cloud, Body, Mode, Options, PointCloud, Transform};

let body = Body::from_usd(&std::fs::read_to_string("robot.usda")?, &Options { padding_m: 0.02, links: None })?;
let posed = body.pose(|joint| joint_positions.get(joint).copied(), &Transform::IDENTITY)?;
let without_body = mask_cloud(&posed, &cloud, Mode::Filter)?;
let labeled = mask_cloud(&posed, &cloud, Mode::Label)?;
```

`BodyMask` keeps a history of joint states and poses the body at each cloud's stamp.

Benchmark (20,000 points around the M20): `cargo run --release --example bench`

License: Apache-2.0
