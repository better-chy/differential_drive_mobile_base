// JY901P body axes, right handed. Angles in the stream are yaw-pitch-roll (ZYX)
// rotations, transmitted in register order (roll, pitch, yaw).
class ImuView {
  constructor() {
    this.canvas = document.getElementById('imu-view');
    this.status = document.getElementById('imu-state');
    this.values = document.getElementById('imu-values');
    const table = document.getElementById('imu-axes');
    this.cells = ['加速度 (g)', '角速度 (°/s)', '磁场 (LSB)'].map(label => {
      const row = table.insertRow();
      const th = document.createElement('th');
      th.scope = 'row';
      th.textContent = label;
      row.append(th);
      return Array.from({length:3}, () => row.insertCell());
    });
    this.arm = document.getElementById('imu-arm');
    this.clear('等待串口连接');
  }

  clear(message) {
    this.sample = null;
    this.roughTime = 0;
    this.arm.checked = false;
    this.arm.disabled = true;
    this.status.textContent = message;
    this.values.textContent = '横滚 —　俯仰 —　航向 —';
    this.cells.flat().forEach(cell => { cell.textContent = '—'; });
    this.draw(null);
  }

  fresh() {
    return this.sample && performance.now() - this.sample.arrived < 300;
  }

  accept(line) {
    const tokens = line.split(' ');
    if (tokens.length !== (tokens[0] === 'IMU9' ? 14 : 11) || !tokens.slice(1).every(v => /^-?\d+$/.test(v))) return false;
    const [stamp, ...raw] = tokens.slice(1).map(Number);
    if (stamp < 0 || stamp > 0xffffffff || raw.some(v => v < -32768 || v > 32767)) return false;
    const prev = this.sample;
    const delta = prev ? (stamp - prev.stamp) >>> 0 : 0;
    if (prev && (delta === 0 || delta >= 0x80000000)) return false;
    const angle = raw.slice(0, 3).map(v => v * 180 / 32768);
    // Project the body gyro onto vertical, including when the module is tilted.
    const roll = angle[0] * Math.PI / 180, pitch = angle[1] * Math.PI / 180;
    const verticalRate = (-Math.sin(pitch)*raw[3] + Math.sin(roll)*Math.cos(pitch)*raw[4] +
      Math.cos(roll)*Math.cos(pitch)*raw[5]) * 2000 / 32768;
    const gz = raw[5] * 2000 / 32768;
    const acc = raw.slice(6, 9).map(v => v * 16 / 32768);
    const dt = delta / 1e6;
    const continuous = prev && dt <= 0.3 && this.fresh();
    const blend = continuous ? Math.exp(-dt / 0.2) : 0;
    const mean = acc.map((v, i) => blend * (prev?.mean[i] ?? v) + (1 - blend) * v);
    const vibration = Math.hypot(...acc.map((v, i) => v - mean[i]));
    this.roughTime = continuous ? Math.max(0, this.roughTime + (vibration > 0.16 ? dt : -dt * 0.5)) : 0;
    const yawRate = continuous ? blend * prev.yawRate + (1 - blend) * verticalRate : verticalRate;
    this.sample = {stamp, angle, gz, yawRate, mean, arrived: performance.now()};
    this.status.textContent = '实时 · 传感器坐标系';
    this.values.textContent = ['横滚', '俯仰', '航向'].map((k,i) => k + ' ' + angle[i].toFixed(1) + '°').join('　') +
      '　Z 轴角速度 ' + gz.toFixed(1) + '°/s';
    const axes = [acc.map(v => v.toFixed(3)), raw.slice(3,6).map(v => (v * 2000 / 32768).toFixed(1)), raw.slice(9)];
    this.cells.forEach((row,i) => row.forEach((cell,j) => {
      cell.textContent = axes[i][j] ?? '—';
    }));
    this.draw(angle);
    return true;
  }

  draw(angle) {
    const ctx = this.canvas.getContext('2d');
    if (!ctx) return;
    const w = this.canvas.width, h = this.canvas.height;
    ctx.clearRect(0, 0, w, h);
    // Orthographic camera looking down from (+X,+Y,+Z).
    const project = ([x,y,z]) => [w/2 + 72*(y-x), h*0.62 + 32*(x+y)-84*z];
    const line = (a,b,color) => {
      ctx.beginPath(); ctx.moveTo(...project(a)); ctx.lineTo(...project(b)); ctx.strokeStyle=color; ctx.stroke();
    };
    for (let i=-3;i<=3;i++) {
      line([i/2,-1.5,-0.28],[i/2,1.5,-0.28],'#cfdbdf');
      line([-1.5,i/2,-0.28],[1.5,i/2,-0.28],'#cfdbdf');
    }
    if (!angle) return;
    const [r,p,y] = angle.map(v => v*Math.PI/180);
    const rotate = ([x,b,c]) => {
      const by=b*Math.cos(r)-c*Math.sin(r), bz=b*Math.sin(r)+c*Math.cos(r);
      const px=x*Math.cos(p)+bz*Math.sin(p);
      return [px*Math.cos(y)-by*Math.sin(y),px*Math.sin(y)+by*Math.cos(y),bz*Math.cos(p)-x*Math.sin(p)];
    };
    const vertices = Array.from({length:8}, (_,i) => rotate([
      i&1 ? 0.95:-0.95, i&2 ? 0.57:-0.57, i&4 ? 0.14:-0.14
    ]));
    const depth = face => face.reduce((v,i) => v+vertices[i][0]+vertices[i][1]+0.76*vertices[i][2],0);
    const faces = [[0,1,3,2],[4,5,7,6],[0,2,6,4],[1,3,7,5],[0,1,5,4],[2,3,7,6]];
    for (const face of faces.sort((a,b) => depth(a)-depth(b))) {
      ctx.beginPath();
      face.forEach((i,j) => {const v=project(vertices[i]); if(j) ctx.lineTo(...v); else ctx.moveTo(...v);});
      ctx.closePath(); ctx.fillStyle=face[0]===4?'#83d9cb':'#468e91'; ctx.fill();
      ctx.strokeStyle='#21575e'; ctx.stroke();
    }
    ctx.font='bold 17px sans-serif';
    for (const [label,axis,color] of [['X',[1.45,0,0],'#ae4137'],['Y',[0,1.35,0],'#1b7661'],['Z',[0,0,1.2],'#285cb3']]) {
      const end=rotate(axis);
      line([0,0,0],end,color);
      ctx.fillStyle=color; ctx.fillText(label,...project(end));
    }
  }
}
