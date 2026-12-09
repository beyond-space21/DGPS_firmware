const DgpsWs = (() => {
  let socket = null;
  let reconnectTimer = null;
  const listeners = new Map();

  function emit(event, data) {
    const cbs = listeners.get(event) || [];
    cbs.forEach((cb) => cb(data));
  }

  function on(event, cb) {
    if (!listeners.has(event)) listeners.set(event, []);
    listeners.get(event).push(cb);
  }

  function connect() {
    if (socket && (socket.readyState === WebSocket.OPEN || socket.readyState === WebSocket.CONNECTING)) {
      socket.close();
    }

    const url = DgpsConfig.getWsUrl();
    emit('status', { connected: false, message: `Connecting to ${url}...` });

    socket = new WebSocket(url);

    socket.onopen = () => {
      emit('status', { connected: true, message: 'Connected' });
      if (reconnectTimer) {
        clearTimeout(reconnectTimer);
        reconnectTimer = null;
      }
    };

    socket.onclose = () => {
      emit('status', { connected: false, message: 'Disconnected — retrying in 3s' });
      reconnectTimer = setTimeout(connect, 3000);
    };

    socket.onerror = () => {
      emit('status', { connected: false, message: 'Connection error' });
    };

    socket.onmessage = (ev) => {
      try {
        const msg = JSON.parse(ev.data);
        emit('message', msg);
        if (msg.type) emit(msg.type, msg);
      } catch (e) {
        console.warn('Invalid JSON', ev.data);
      }
    };
  }

  function send(obj) {
    if (socket && socket.readyState === WebSocket.OPEN) {
      socket.send(JSON.stringify(obj));
    }
  }

  return { connect, send, on };
})();
