const DgpsConfig = (() => {
  const STORAGE_KEY = 'dgps_ws_url';
  const DEFAULT_URL = 'ws://dgps-rover.local:8080/ws';

  function getWsUrl() {
    return localStorage.getItem(STORAGE_KEY) || DEFAULT_URL;
  }

  function setWsUrl(url) {
    localStorage.setItem(STORAGE_KEY, url);
  }

  return { getWsUrl, setWsUrl, DEFAULT_URL };
})();
