// The points of a PointCloud2 as arrays, worked out once for each message
/** local: 카메라 프레임의 점, world: map 으로 옮긴 것 (pose 로 옮겼다) */
interface Live { local: Float32Array; rgb8: Uint8Array; count: number; world: Float32Array; pose: string }
export type Cloud = SrfViz.Messages[21] & { _live?: Live | null };

export function liveOf(cloud: Cloud) {
  if (cloud._live === undefined) cloud._live = unpack(cloud);
  return cloud._live;
}

function unpack(cloud: Cloud): Live | null {
  const field = (name: string) => cloud.fields.find((f) => f.name === name);
  const fx = field('x'), fy = field('y'), fz = field('z'), frgb = field('rgb');
  const count = cloud.width * cloud.height, step = cloud.point_step;
  if (!fx || !fy || !fz || !step || cloud.is_bigendian || cloud.data.length < count * step) return null;
  const view = new DataView(cloud.data.buffer, cloud.data.byteOffset, cloud.data.byteLength);
  const local = new Float32Array(count * 3), rgb8 = new Uint8Array(count * 3);
  let n = 0;
  for (let k = 0; k < count; ++k) {
    const at = k * step, x = view.getFloat32(at + fx.offset, true), y = view.getFloat32(at + fy.offset, true), z = view.getFloat32(at + fz.offset, true);
    if (!Number.isFinite(x) || !Number.isFinite(y) || !Number.isFinite(z)) continue;
    const rgb = frgb ? view.getUint32(at + frgb.offset, true) : 0xb4b4b4;
    local.set([x, y, z], n * 3), rgb8.set([(rgb >> 16) & 255, (rgb >> 8) & 255, rgb & 255], n * 3), ++n;
  }
  return { local, rgb8, count: n, world: new Float32Array(n * 3), pose: '' };
}
