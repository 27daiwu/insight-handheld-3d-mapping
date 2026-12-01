// dom.js — DOM helper h(), formatters, toast, download helper. No dependencies.
import { t } from './i18n.js';

/** h('div.cls#id', {attr:..., onclick:fn, dataset:{}}, ...children) */
export function h(spec, attrs, ...kids) {
  const m = /^([a-z0-9]*)((?:[.#][\w-]+)*)$/i.exec(spec) || [];
  const el = document.createElement(m[1] || 'div');
  for (const part of (m[2] || '').match(/[.#][\w-]+/g) || []) {
    if (part[0] === '.') el.classList.add(part.slice(1)); else el.id = part.slice(1);
  }
  if (attrs && (typeof attrs !== 'object' || attrs instanceof Node || Array.isArray(attrs))) { kids.unshift(attrs); attrs = null; }
  for (const [k, v] of Object.entries(attrs || {})) {
    if (v == null || v === false) continue;
    if (k.startsWith('on')) el.addEventListener(k.slice(2), v);
    else if (k === 'dataset') Object.assign(el.dataset, v);
    else if (k === 'style' && typeof v === 'object') Object.assign(el.style, v);
    else if (k === 'class') el.className += ' ' + v;
    else if (k in el && k !== 'list') { try { el[k] = v; } catch { el.setAttribute(k, v); } }
    else el.setAttribute(k, v === true ? '' : v);
  }
  append(el, kids); return el;
}
function append(el, kids) {
  for (const k of kids.flat(3)) { if (k == null || k === false) continue; el.append(k instanceof Node ? k : document.createTextNode(String(k))); }
}
export function clear(el) { while (el.firstChild) el.removeChild(el.firstChild); return el; }
export function setChildren(el, ...kids) { clear(el); append(el, kids); return el; }
export const $ = (s, r = document) => r.querySelector(s);
export const $$ = (s, r = document) => [...r.querySelectorAll(s)];

// ------------------------------------------------------------------ formatting
export function fmtBytes(n) {
  if (n == null || isNaN(n)) return '—';
  const u = ['B', 'KB', 'MB', 'GB', 'TB']; let i = 0;
  while (n >= 1024 && i < 4) { n /= 1024; i++; }
  return n.toFixed(n >= 100 || i === 0 ? 0 : 1) + ' ' + u[i];
}
export function fmtDur(s) {
  if (s == null || isNaN(s)) return '—';
  s = Math.max(0, Math.round(s));
  const hh = Math.floor(s / 3600), mm = Math.floor(s % 3600 / 60), ss = s % 60;
  return (hh ? hh + ':' + String(mm).padStart(2, '0') : String(mm)) + ':' + String(ss).padStart(2, '0');
}
export function fmtCount(n) {
  if (n == null) return '—';
  if (n >= 1e6) return (n / 1e6).toFixed(2) + ' M';
  if (n >= 1e3) return (n / 1e3).toFixed(1) + ' k';
  return String(n);
}
/** Adaptive metric length: m / cm / mm. */
export function fmtLen(m) {
  const a = Math.abs(m);
  if (a >= 1) return m.toFixed(3) + ' m';
  if (a >= 0.01) return (m * 100).toFixed(2) + ' cm';
  return (m * 1000).toFixed(2) + ' mm';
}
export const fmtNum = (v, d = 3) => (v == null || isNaN(v) ? '—' : Number(v).toFixed(d));
export function fmtTime(iso) {
  if (!iso) return '—';
  const d = typeof iso === 'number' ? new Date(iso * 1000) : new Date(iso);
  return isNaN(d) ? String(iso) : d.toTimeString().slice(0, 8);
}

// ------------------------------------------------------------------ toast / download
let toastBox;
export function toast(msg, kind = 'info', ms = 3500) {
  if (!toastBox) toastBox = document.body.appendChild(h('div#toasts', { role: 'status', 'aria-live': 'polite' }));
  const el = h('div.toast.' + kind, msg); toastBox.append(el);
  setTimeout(() => { el.classList.add('out'); setTimeout(() => el.remove(), 300); }, ms);
}
export function download(url, filename) {
  const a = h('a', { href: url, download: filename || '' }); document.body.append(a); a.click(); a.remove();
}
export function saveBlob(blob, filename) {
  const url = URL.createObjectURL(blob); download(url, filename); setTimeout(() => URL.revokeObjectURL(url), 5000);
}
export const tip = (el, key) => { el.title = t(key); return el; };
export function debounce(fn, ms) { let id; return (...a) => { clearTimeout(id); id = setTimeout(() => fn(...a), ms); }; }
