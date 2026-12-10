// The Android APK serves this adapter before the desktop controller starts.
(() => {
  let current, nextId = 0;
  const serial = new EventTarget();
  class AndroidPort {
    constructor() { this.id = ++nextId; }
    open() {
      current = this;
      return new Promise((resolve, reject) => {
        this.ready = resolve;
        this.failed = reject;
        UsbHost.open(this.id);
      });
    }
    opened() {
      const id = this.id;
      this.readable = new ReadableStream({start: controller => { this.input = controller; }});
      this.writable = new WritableStream({write: bytes => {
        const error = UsbHost.write(id, new TextDecoder().decode(bytes));
        if (error) throw new Error(error);
      }});
      this.ready();
    }
    async close() {
      if (current === this) current = null;
      UsbHost.close(this.id);
    }
  }
  window.onChassisUsb = (id, event, data) => {
    if (!current || current.id !== id) return;
    if (event === 'open') {
      if (data) controller.log('info', '已打开 ' + data);
      current.opened();
    }
    if (event === 'data' && current.input) {
      current.input.enqueue(Uint8Array.from(atob(data), c => c.charCodeAt(0)));
    }
    if (event === 'error') {
      const old = current;
      current = null;
      if (old.input) old.input.error(new Error(data));
      else old.failed(new Error(data));
    }
  };
  serial.requestPort = async () => new AndroidPort();
  Object.defineProperty(navigator, 'serial', {value:serial, configurable:true});
  document.addEventListener('DOMContentLoaded', () => {
    document.getElementById('connect-button').textContent = '连接 USB 串口';
    document.getElementById('connection-detail').textContent = '通过扩展坞连接 DAPLink、CH340 等 USB 串口。';
    document.getElementById('download-log-button').addEventListener('click', event => {
      event.stopImmediatePropagation();
      UsbHost.exportLog(controller.logLines.join('\r\n'));
    }, true);
  });
})();
