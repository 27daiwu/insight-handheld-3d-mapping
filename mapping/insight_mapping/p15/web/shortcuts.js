// shortcuts.js — global keyboard shortcuts (table documented in panels/help.js). Ignored while typing in form fields.
import { bus, UI, setUI } from './state.js';

const COLORS = ['rgb', 'height', 'depth', 'normal', 'flat'];
export function installShortcuts(viewer, input, ui) {
  window.addEventListener('keydown', (e) => {
    if (e.target.closest?.('input,textarea,select,[contenteditable]') && e.key !== 'Escape') return;
    if (e.ctrlKey || e.metaKey || e.altKey) return;
    const k = e.key, K = k.length === 1 ? k.toLowerCase() : k;
    const tog = (g, key, fn) => { setUI(g, key, !UI[g][key]); bus.emit('view:sync'); fn?.(); viewer.invalidate(); };
    switch (K) {
      case 'f': viewer.fit(); break;
      case '1': viewer.preset('top'); break; case '2': viewer.preset('front'); break; case '3': viewer.preset('side'); break; case '4': viewer.preset('iso'); break;
      case 'm': input.setMode(input.mode === 'measure' ? 'orbit' : 'measure'); break;
      case 'Escape': if (!document.getElementById('help').hidden) bus.emit('help:toggle'); else input.cancel(); break;
      case 'Delete': case 'Backspace': bus.emit('key:delete'); break;
      case 'p': tog('layers', 'points', () => viewer.reloadLayer('points')); break;
      case 'g': tog('layers', 'mesh', () => viewer.reloadLayer('mesh')); break;
      case 't': tog('layers', 'trajectory'); break;
      case 'b': tog('view', 'bbox', () => { viewer.staticDirty = true; }); break;
      case 'l': tog('view', 'light'); break;
      case 'v': tog('view', 'wire'); break;
      case 'z': tog('view', 'zclip'); break;
      case 'c': setUI('view', 'color', COLORS[(COLORS.indexOf(UI.view.color) + 1) % COLORS.length]); bus.emit('view:sync'); viewer.invalidate(); break;
      case 'S': if (e.shiftKey) ui.shot(); break;
      case '[': bus.emit('layout:toggle', 'left'); break; case ']': bus.emit('layout:toggle', 'right'); break; case '`': bus.emit('layout:toggle', 'dock'); break;
      case '?': bus.emit('help:toggle'); break;
      default: return;
    }
    e.preventDefault();
  });
}
