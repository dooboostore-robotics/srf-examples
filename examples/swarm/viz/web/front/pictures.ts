// 그림 → 드론의 점과 불빛 색. 그림은 W × H 화소의 canvas 다
const PICTURES = {
  heart: (c: CanvasRenderingContext2D) => { c.fillStyle = '#ff2f5e'; c.beginPath(); c.moveTo(0, .92); c.bezierCurveTo(-1.35, .05, -.95, -.95, -.38, -.82); c.bezierCurveTo(-.12, -.77, 0, -.55, 0, -.42); c.bezierCurveTo(0, -.55, .12, -.77, .38, -.82); c.bezierCurveTo(.95, -.95, 1.35, .05, 0, .92); c.fill(); },
  star: (c: CanvasRenderingContext2D) => { c.fillStyle = '#ffd23a'; c.beginPath(); for (let i = 0; i < 10; i++) { const r = i % 2 ? .42 : 1, a = -Math.PI / 2 + i * Math.PI / 5; c.lineTo(r * Math.cos(a), r * Math.sin(a)); } c.fill(); },
  smile: (c: CanvasRenderingContext2D) => { c.lineWidth = .17; c.strokeStyle = '#ffd23a'; c.beginPath(); c.arc(0, 0, .88, 0, 7); c.stroke(); c.fillStyle = '#57d0ff'; for (const x of [-.34, .34]) { c.beginPath(); c.arc(x, -.26, .13, 0, 7); c.fill(); } c.strokeStyle = '#ff5b5b'; c.beginPath(); c.arc(0, .02, .48, .35, Math.PI - .35); c.stroke(); },
  rocket: (c: CanvasRenderingContext2D) => { c.fillStyle = '#e9f1ff'; c.beginPath(); c.moveTo(0, -1); c.quadraticCurveTo(.42, -.5, .3, .42); c.lineTo(-.3, .42); c.quadraticCurveTo(-.42, -.5, 0, -1); c.fill(); c.fillStyle = '#ff3b3b'; for (const s of [-1, 1]) { c.beginPath(); c.moveTo(s * .3, 0); c.lineTo(s * .68, .58); c.lineTo(s * .3, .42); c.fill(); } c.fillStyle = '#37b6ff'; c.beginPath(); c.arc(0, -.28, .16, 0, 7); c.fill(); c.fillStyle = '#ffa11f'; c.beginPath(); c.moveTo(-.2, .5); c.lineTo(0, 1); c.lineTo(.2, .5); c.fill(); },
  ring: (c: CanvasRenderingContext2D) => { for (let i = 0; i < 60; i++) { c.fillStyle = `hsl(${i * 6} 100% 60%)`; const a = i / 60 * 2 * Math.PI; c.beginPath(); c.arc(.85 * Math.cos(a), .85 * Math.sin(a), .07, 0, 7); c.fill(); } },
  // 큰 덩어리와 뚜렷한 색만: 점이 48 개면 작은 것은 안 보인다
  tree: (c: CanvasRenderingContext2D) => { c.fillStyle = '#1fd65a'; for (const [top, bottom, half] of [[-.78, -.2, .42], [-.4, .25, .64], [0, .72, .86]]) { c.beginPath(); c.moveTo(0, top); c.lineTo(half, bottom); c.lineTo(-half, bottom); c.fill(); } c.fillStyle = '#c98343'; c.fillRect(-.14, .74, .28, .3); for (const [x, y, color] of [[0, -.9, '#ffe14a'], [-.16, -.3, '#ff3b3b'], [.26, .06, '#4aa8ff'], [-.32, .2, '#ffd23a'], [.52, .6, '#ff3b3b'], [-.02, .5, '#ff5fd2'], [-.58, .62, '#4aa8ff']] as [number, number, string][]) { c.fillStyle = color; c.beginPath(); c.arc(x, y, .14, 0, 7); c.fill(); } },
  santa: (c: CanvasRenderingContext2D) => { const dot = (x: number, y: number, r: number, color: string) => { c.globalCompositeOperation = 'destination-out'; c.beginPath(); c.arc(x, y, r + .13, 0, 7); c.fill(); c.globalCompositeOperation = 'source-over'; c.fillStyle = color; c.beginPath(); c.arc(x, y, r, 0, 7); c.fill(); }; c.fillStyle = '#ffffff'; c.beginPath(); c.arc(0, .28, .8, -.1, Math.PI + .1); c.fill(); c.fillStyle = '#ffb58a'; c.beginPath(); c.arc(0, .1, .5, 0, 7); c.fill(); c.fillStyle = '#ff2a2a'; c.beginPath(); c.moveTo(-.66, -.42); c.quadraticCurveTo(-.45, -1.1, .2, -1.08); c.quadraticCurveTo(.8, -1, 1, -.5); c.lineTo(.66, -.42); c.fill(); c.fillStyle = '#ffffff'; c.fillRect(-.8, -.44, 1.6, .16); c.beginPath(); c.arc(1.05, -.4, .15, 0, 7); c.fill(); dot(-.24, 0, .09, '#4aa8ff'); dot(.24, 0, .09, '#4aa8ff'); dot(0, .3, .12, '#ff2a2a'); },
  rudolph: (c: CanvasRenderingContext2D) => { c.strokeStyle = '#ffd08a'; c.lineWidth = .1; for (const s of [-1, 1]) { c.beginPath(); c.moveTo(s * .22, -.42); c.lineTo(s * .5, -1); c.moveTo(s * .36, -.7); c.lineTo(s * .86, -.92); c.stroke(); } c.fillStyle = '#d98a45'; for (const s of [-1, 1]) { c.beginPath(); c.ellipse(s * .68, -.28, .24, .12, -s * .35, 0, 7); c.fill(); } c.beginPath(); c.ellipse(0, .2, .5, .74, 0, 0, 7); c.fill(); c.fillStyle = '#ffffff'; for (const x of [-.2, .2]) { c.beginPath(); c.arc(x, -.12, .12, 0, 7); c.fill(); } c.fillStyle = '#ff1f1f'; c.beginPath(); c.arc(0, .56, .26, 0, 7); c.fill(); },
  gift: (c: CanvasRenderingContext2D) => { c.fillStyle = '#ff2f4e'; c.fillRect(-.72, -.16, 1.44, 1.1); c.fillRect(-.84, -.42, 1.68, .28); c.fillStyle = '#ffe14a'; c.fillRect(-.13, -.42, .26, 1.36); c.strokeStyle = '#ffe14a'; c.lineWidth = .13; for (const s of [-1, 1]) { c.beginPath(); c.moveTo(0, -.46); c.bezierCurveTo(s * .3, -1.15, s * .95, -.95, 0, -.46); c.stroke(); } },
  wave: (c: CanvasRenderingContext2D) => { c.lineWidth = .16; for (const [y, color] of [[-.5, '#38e0ff'], [0, '#5a8bff'], [.5, '#a86bff']] as [number, string][]) { c.strokeStyle = color; c.beginPath(); for (let x = -1.3; x <= 1.3; x += .05) c.lineTo(x, y + .22 * Math.sin(x * 4.5 + y * 2)); c.stroke(); } },
};
export type Picture = keyof typeof PICTURES;
export const W = 240, H = 150;

export function blank() {
  const canvas = document.createElement('canvas');
  canvas.width = W; canvas.height = H;
  return canvas;
}
export function picture(name: Picture) {
  const canvas = blank(), c = canvas.getContext('2d')!;
  c.translate(W / 2, H / 2); c.scale(68, 68); c.lineCap = c.lineJoin = 'round';
  PICTURES[name](c);
  return canvas;
}
export function writing(text: string, color: string) {
  const canvas = blank(), c = canvas.getContext('2d')!;
  c.font = 'bold 100px system-ui'; c.textAlign = 'center'; c.textBaseline = 'middle';
  const wide = Math.max(1, c.measureText(text).width), k = Math.min(1.25, (W - 12) / wide);
  c.translate(W / 2, H / 2); c.scale(k, k); c.fillStyle = color; c.fillText(text, 0, 6);
  return canvas;
}

// 칠한 화소를 n 개의 고른 점으로: 서로 멀리 (가장 먼 화소부터) 고른 뒤, 가까운 화소들의 가운데로 몇 번 옮긴다 (Lloyd)
export function sample(canvas: HTMLCanvasElement, n: number) {
  const { data } = canvas.getContext('2d')!.getImageData(0, 0, W, H), ink: number[][] = [];
  for (let y = 0; y < H; y += 2) for (let x = 0; x < W; x += 2) { const i = 4 * (y * W + x); if (data[i + 3] > 100 && data[i] + data[i + 1] + data[i + 2] > 90) ink.push([x, y, data[i], data[i + 1], data[i + 2]]); }
  if (ink.length < n) return null;
  const far = new Float32Array(ink.length).fill(1e9), chosen = [ink[0].slice()];
  while (chosen.length < n) {
    const last = chosen[chosen.length - 1];
    let best = 0;
    ink.forEach((p, i) => { far[i] = Math.min(far[i], (p[0] - last[0]) ** 2 + (p[1] - last[1]) ** 2); if (far[i] > far[best]) best = i; });
    chosen.push(ink[best].slice());
  }
  for (let round = 0; round < 12; round++) {
    const sum = chosen.map(() => [0, 0, 0]);
    for (const p of ink) { let best = 0, d = 1e9; chosen.forEach((q, i) => { const e = (p[0] - q[0]) ** 2 + (p[1] - q[1]) ** 2; if (e < d) d = e, best = i; }); const s = sum[best]; s[0] += p[0]; s[1] += p[1]; s[2]++; }
    chosen.forEach((q, i) => { if (sum[i][2]) q[0] = sum[i][0] / sum[i][2], q[1] = sum[i][1] / sum[i][2]; });
  }
  let near = 1e9;
  for (let i = 0; i < n; i++) for (let j = 0; j < i; j++) near = Math.min(near, Math.hypot(chosen[i][0] - chosen[j][0], chosen[i][1] - chosen[j][1]));
  if (!(near > .5)) return null;
  return {
    size: near,  // 화소: 가장 가까운 두 점
    points: chosen.map(([x, y]) => [x - W / 2, H / 2 - y]),
    colors: chosen.map(([x, y]) => { const p = ink.reduce((a, b) => ((b[0] - x) ** 2 + (b[1] - y) ** 2 < (a[0] - x) ** 2 + (a[1] - y) ** 2 ? b : a)); return [p[2] / 255, p[3] / 255, p[4] / 255]; }),
  };
}


// 사진 · 그림 파일 → 드론이 그릴 것만. 바탕은 가장자리에서 이어진 비슷한 색 (투명하면 투명한 곳), 어두운 색은 불빛이 되게 밝힌다
//   tolerance: 바탕으로 볼 색의 차이, outline: 테두리와 안쪽의 뚜렷한 선만
// ponytail: 바탕이 한 가지 색에 가까워야 잘 된다. 복잡한 사진까지 하려면 사람 · 물체를 오려 내는 모델이 필요하다
export function cut(source: HTMLCanvasElement, tolerance: number, outline: boolean) {
  const out = blank(), c = out.getContext('2d')!, image = source.getContext('2d')!.getImageData(0, 0, W, H), { data } = image, size = W * H;
  const box = [W, H, 0, 0];  // 그림이 있는 네모 (둘레의 빈 곳은 그림이 아니다)
  for (let i = 0; i < size; i++) if (data[4 * i + 3] > 100) { const x = i % W, y = (i / W) | 0; box[0] = Math.min(box[0], x); box[1] = Math.min(box[1], y); box[2] = Math.max(box[2], x); box[3] = Math.max(box[3], y); }
  if (box[2] <= box[0]) return out;
  const edge: number[] = [], ink = new Uint8Array(size);
  for (let x = box[0]; x <= box[2]; x++) edge.push(box[1] * W + x, box[3] * W + x);
  for (let y = box[1]; y <= box[3]; y++) edge.push(y * W + box[0], y * W + box[2]);
  const clear = edge.filter((i) => data[4 * i + 3] <= 100).length > edge.length * .3, back = [0, 1, 2].map((k) => edge.map((i) => data[4 * i + k]).sort((a, b) => a - b)[edge.length >> 1]);
  const far = (i: number, j: number[]) => Math.hypot(data[4 * i] - j[0], data[4 * i + 1] - j[1], data[4 * i + 2] - j[2]);
  for (let i = 0; i < size; i++) ink[i] = data[4 * i + 3] > 100 ? 1 : 0;
  if (!clear) {
    const queue = edge.filter((i) => far(i, back) < tolerance);
    for (const i of queue) ink[i] = 0;
    while (queue.length) { const i = queue.pop()!, x = i % W; for (const j of [x ? i - 1 : -1, x < W - 1 ? i + 1 : -1, i - W, i + W]) if (j >= 0 && j < size && ink[j] && far(j, back) < tolerance) ink[j] = 0, queue.push(j); }
  }
  const line = new Uint8Array(size);
  if (outline) for (let i = 0; i < size; i++) {
    if (!ink[i]) continue;
    const x = i % W, y = (i / W) | 0;
    let border = x < 3 || y < 3 || x > W - 4 || y > H - 4;
    for (let r = 1; r <= 3 && !border; r++) border = !ink[i - r] || !ink[i + r] || !ink[i - r * W] || !ink[i + r * W];
    if (!border) { const at = (j: number) => [data[4 * j], data[4 * j + 1], data[4 * j + 2]]; border = far(i - 2, at(i + 2)) > 110 || far(i - 2 * W, at(i + 2 * W)) > 110; }
    line[i] = border ? 1 : 0;
  }
  for (let i = 0; i < size; i++) {
    const rgb = [data[4 * i], data[4 * i + 1], data[4 * i + 2]], most = Math.max(...rgb), dark = most < 60;
    rgb.forEach((v, k) => { data[4 * i + k] = dark ? 235 : Math.min(255, v * 255 / most); });
    data[4 * i + 3] = (outline ? line : ink)[i] ? 255 : 0;
  }
  c.putImageData(image, 0, 0);
  return out;
}
