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
  byId('message').textContent = text;
  byId('message').classList.toggle('error', error);
}

function renderMobileUrl(data) {
  const topbar = document.querySelector('.topbar');
  if (!topbar) return;
  let badge = byId('mobile-url');
  if (!badge) {
    badge = document.createElement('span');
    badge.id = 'mobile-url';
    badge.className = 'mobile-url';
    const brand = topbar.querySelector('.brand');
    if (brand) brand.after(badge);
    else topbar.prepend(badge);
  }
  const access = data.access || {};
  const primary = access.url || (Array.isArray(data.access_urls) && data.access_urls.length ? data.access_urls[0] : '');
  const ssid = access.ssid ? `${access.mode === 'ap' ? '热点' : 'Wi-Fi'}：${access.ssid} · ` : '';
  badge.textContent = primary ? `${ssid}手机访问：${primary}` : '手机访问：未连无线局域网';
  badge.classList.toggle('online', Boolean(primary));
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
