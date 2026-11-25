export const byId = id => document.getElementById(id);

async function request(path, options) {
  const response = await fetch(path, options);
  const result = await response.json();
  if (!response.ok) throw new Error(result.error);
  return result;
}

export const status = () => request('/workflow/status');
export const hardware = () => request('/workflow/hardware');
export const act = (action, options = {}) => request('/workflow/action', {
  method: 'POST',
  headers: { 'Content-Type': 'application/json' },
  body: JSON.stringify({ action, ...options })
});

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
}

export async function poll(update) {
  try {
    const data = await status();
    renderMobileUrl(data);
    update(data);
  } catch (error) {
    showMessage(error.message, true);
  }
  setTimeout(() => poll(update), 550);
}
