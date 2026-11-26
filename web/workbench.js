import { qrSvg } from './qr.js';

export const byId = id => document.getElementById(id);

let pollHandler = null;
let pollTimer = null;
let lastQrUrl = '';

async function request(path, options) {
  const response = await fetch(path, options);
  const result = await response.json();
  if (!response.ok) throw new Error(result.error);
  return result;
}

export const status = () => request('/workflow/status');
export const hardware = () => request('/workflow/hardware');
export const act = async (action, options = {}) => {
  try {
    return await request('/workflow/action', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ action, ...options })
    });
  } finally {
    if (pollHandler) {
      clearTimeout(pollTimer);
      pollTimer = setTimeout(() => poll(pollHandler), 20);
    }
  }
};

export function showMessage(text, error = false) {
  const el = byId('message');
  if (!el) return;
  el.textContent = text || '';
  el.classList.toggle('error', Boolean(error && text));
}

function renderMobileUrl(data) {
  const btn = byId('mobile-url-btn');
  const pop = byId('mobile-url-popover');
  if (!btn || !pop) return;
  if (!btn.dataset.bound) {
    btn.dataset.bound = '1';
    btn.addEventListener('click', ev => {
      ev.stopPropagation();
      pop.hidden = !pop.hidden;
    });
    document.addEventListener('click', ev => {
      if (!pop.hidden && !pop.contains(ev.target) && ev.target !== btn) pop.hidden = true;
    });
  }
  const access = data.access || {};
  const primary = access.url || (Array.isArray(data.access_urls) && data.access_urls.length ? data.access_urls[0] : '');
  const ssid = access.ssid ? `${access.mode === 'ap' ? '热点' : 'Wi-Fi'} · ${access.ssid}` : '局域网';
  const ssidEl = byId('mobile-url-ssid');
  const urlEl = byId('mobile-url-value');
  if (ssidEl) ssidEl.textContent = ssid;
  if (urlEl) urlEl.textContent = primary || '未连无线局域网';
  let qrEl = byId('mobile-url-qr');
  if (!qrEl) {
    qrEl = document.createElement('div');
    qrEl.id = 'mobile-url-qr';
    qrEl.className = 'mobile-qr';
    pop.appendChild(qrEl);
  }
  if (primary !== lastQrUrl) {
    lastQrUrl = primary;
    qrEl.innerHTML = primary ? qrSvg(primary, 148) : '';
  }
  qrEl.hidden = !primary || !qrEl.innerHTML;
}

export async function poll(update) {
  pollHandler = update;
  clearTimeout(pollTimer);
  let delay = 550;
  try {
    const data = await status();
    if (data?.busy) delay = 150;
    renderMobileUrl(data);
    update(data);
  } catch (error) {
    showMessage(error.message, true);
  }
  pollTimer = setTimeout(() => poll(update), delay);
}
