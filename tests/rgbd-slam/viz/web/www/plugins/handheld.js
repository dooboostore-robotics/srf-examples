import { element, button, buttonRow } from './util.js';
import { drawSlamConfig, watchSlamConfig } from './slam_config.js';  // srf-nav

// 테스트 패널 (rgbd_slam_real): 시작 → 5 초 뒤 그 자리에서 SLAM · 기록을 새로 시작, 끝 → 기록을 닫는다. 상태 = 토픽 handheld/session (JSON {state, text, seconds})
//   카메라를 들고 노트북에서 떨어져 있으므로 소리로도 알린다: 셀 때마다 짧게, 시작할 때 길게
const COLOR = { countdown: '#f0c060', running: '#54d18c', stopped: '#8ab4f8', error: '#ff6b6b' };

export function init(host) {
  const body = host.addPanel('SLAM Test (손에 든 카메라)');
  const actions = buttonRow(body);
  const big = element('div');
  big.style.cssText = 'font-size: 44px; font-weight: 700; text-align: center; padding: 10px 0 2px; min-height: 56px;';
  const text = element('div');
  text.style.cssText = 'padding: 4px 0 8px; line-height: 1.5; overflow-wrap: anywhere;';
  const rates = element('div');
  rates.style.cssText = 'font-variant-numeric: tabular-nums; padding: 4px 0;';
  const align = element('div');  // 묶은 폰의 각도 찾기: 카메라를 들고 떨어져서도 읽히게 크게
  align.style.cssText = 'display: none; padding: 8px 0; line-height: 1.35; font-size: 24px; font-weight: 700; overflow-wrap: anywhere;';
  const setup = element('div');
  body.append(big, rates, align, text, setup);
  watchSlamConfig(host, body, (config) => drawSlamConfig(setup, config, { slow: 25 }));  // 25 아래면 빨갛게: 장 사이가 벌어지면 돌기를 놓친다
  host.onTopic('handheld/rates', (message) => {
    let fps;
    try { fps = JSON.parse(String(message.data || '{}')); } catch { return; }
    rates.replaceChildren();
    if ('phone' in fps && !fps.phone_gyro) rates.append(element('div', '', `아이폰 IMU ${fps.phone} Hz · 녹화만 (SLAM 에는 안 씀)`));
    if (!('record_mb' in fps)) return;  // 기록 중일 때만: 버리거나 크기가 안 늘면 빨갛게 (디스크가 밀렸거나 찼다)
    const record = element('div', '', `기록 ${fps.record_mb} MB (${fps.record_mb_s} MB/s) · 버림 ${fps.record_dropped}`);
    record.style.cssText = 'padding: 12px 0; border-top: 1px solid #1e2734;';
    record.style.color = fps.record_dropped > 0 || fps.record_mb_s <= 0 ? '#ff6b6b' : '#54d18c';
    rates.append(record);
  });

  let audio = null;
  const beep = (hertz, seconds) => {
    if (!audio) return;  // 버튼을 눌러야 브라우저가 소리를 허락한다
    const tone = audio.createOscillator(), gain = audio.createGain();
    tone.frequency.value = hertz;
    gain.gain.value = 0.15;
    tone.connect(gain).connect(audio.destination);
    tone.start();
    tone.stop(audio.currentTime + seconds);
  };
  const call = async (method) => {
    audio ??= new AudioContext();
    const reply = await host.rpc(method).catch((error) => ({ error: error.message }));
    if (reply?.error) host.toast?.(reply.error);
  };
  const start = button(actions, '▶ 시작 (5초 뒤)', () => call('handheld/start'));
  button(actions, '■ 끝', () => call('handheld/stop'));
  start.style.fontWeight = '700';

  let aligned = '';
  host.onTopic('handheld/phone_align', (message) => {
    if (aligned === message.data) return;
    let now, before = {};
    try { now = JSON.parse(String(message.data || '{}')); if (aligned) before = JSON.parse(aligned); } catch { return; }
    aligned = message.data;
    const line = (words, color, size) => {
      const one = element('div', '', words);
      one.style.color = color;
      if (size) one.style.fontSize = size;
      return one;
    };
    const axes = [['좌우로 돌리기 ("아니오")', 'yaw'], ['앞뒤로 끄덕이기 ("네")', 'pitch'], ['기울이기 ("갸우뚱")', 'roll']];
    if (!now.gyro) return;  // 폰을 SLAM 에 쓰지 않는 설정: 흔들라고 하지 않는다
    align.style.display = '';
    align.replaceChildren(
      now.state === 'turning' ? line(now.gyro ? '아직 걷지 마세요 — 제자리에서 흔들기' : '제자리에서 흔들기', '#f0c060')
        : now.state === 'found' ? line(now.gyro ? '이제 걸으세요' : now.text, '#54d18c')
          : line(now.gyro ? '아이폰 없이 가는 중' : now.text, '#ff6b6b'),
      ...(now.gyro && now.state !== 'turning' ? [line(now.text, now.state === 'found' ? '#54d18c' : '#ff6b6b', '15px')] : []),
      ...(now.state === 'found' ? [] : [line('노트북 (묶은 덩어리) 째로, 저마다 세 번. 한 번에 2 초쯤, 25–30° 로 크게', '#8a96a8', '15px')]),
      ...(now.state === 'found' ? [] : axes.map(([name, key]) => line(`${name} ${now.turned[key]}° ${now.turned[key] >= now.enough ? '✓' : ''}`, now.turned[key] >= now.enough ? '#54d18c' : '#8a96a8', '18px'))),
      ...(now.state === 'turning' && now.text ? [line(now.text, '#ff6b6b', '15px')] : []));
    if (now.state === 'found') beep(1000, 0.15), setTimeout(() => beep(1320, 0.4), 200);
    else if (now.state === 'failed' && before.state !== 'failed') beep(300, 0.3), setTimeout(() => beep(300, 0.6), 450);
    else if (before.turned && axes.some(([, key]) => before.turned[key] < now.enough && now.turned[key] >= now.enough)) beep(880, 0.15);  // 한 축을 다 돌렸다
  });

  let last = '';
  host.onTopic('handheld/session', (message) => {
    let now;
    try { now = JSON.parse(String(message.data || '{}')); } catch { return; }
    if (last === message.data) return;  // latched 가 다시 와도 소리는 한 번
    last = message.data;
    big.textContent = now.state === 'countdown' ? String(now.seconds) : now.state === 'running' ? 'SLAM 중' : now.state === 'stopped' ? '끝' : now.state === 'error' ? '카메라 ✕' : now.state === 'wait' ? '…' : '준비';
    big.style.color = COLOR[now.state] || '';
    text.textContent = (now.text || '');
    if (now.state === 'stopped') align.style.display = 'none';
    if (now.state === 'countdown') align.style.display = 'none', aligned = '';
    if (now.state === 'countdown') beep(660, 0.12);
    else if (now.state === 'running') beep(1000, 0.6);
    else if (now.state === 'stopped') beep(440, 0.3);
  });
}
