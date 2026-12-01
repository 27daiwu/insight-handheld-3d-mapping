// icons.js — inline SVG icon set (24x24 viewBox, stroke = currentColor). icon(name) -> <svg> element.
const P = {
  fit: 'M4 9V4h5M20 9V4h-5M4 15v5h5M20 15v5h-5M9 12h6M12 9v6',
  top: 'M12 3l8 4.5v9L12 21l-8-4.5v-9zM12 3v9m0 0l8-4.5M12 12L4 7.5',
  front: 'M5 6h14v12H5zM5 10h14',
  side: 'M7 5l10 3v11l-10-3zM7 5v11',
  iso: 'M12 3l8 4.5v9L12 21l-8-4.5v-9zM12 12v9m0-9l8-4.5M12 12L4 7.5',
  ruler: 'M3 17L17 3l4 4L7 21zM8 12l2 2M11 9l2 2M14 6l2 2',
  camera: 'M4 8h4l2-3h4l2 3h4v11H4zM12 17a3.5 3.5 0 100-7 3.5 3.5 0 000 7',
  help: 'M12 21a9 9 0 100-18 9 9 0 000 18zM9.5 9.5a2.5 2.5 0 115 0c0 1.5-2.5 2-2.5 3.5M12 17v.01',
  play: 'M7 4l13 8-13 8z', pause: 'M7 4h4v16H7zM13 4h4v16h-4z',
  layers: 'M12 3l9 5-9 5-9-5zM3 13l9 5 9-5M3 17.5l9 5 9-5',
  trash: 'M5 7h14M10 7V4h4v3M7 7l1 13h8l1-13M10 11v6M14 11v6',
  download: 'M12 4v11m0 0l-4-4m4 4l4-4M5 20h14',
  x: 'M6 6l12 12M18 6L6 18', chevron: 'M8 10l4 4 4-4', chevronR: 'M10 8l4 4-4 4',
  panelL: 'M4 5h16v14H4zM9 5v14', panelR: 'M4 5h16v14H4zM15 5v14', panelB: 'M4 5h16v14H4zM4 14h16',
  focus: 'M4 9V4h5M20 9V4h-5M4 15v5h5M20 15v5h-5', play2: 'M6 4l14 8-14 8z', stop: 'M6 6h12v12H6z', plus: 'M12 5v14M5 12h14',
  refresh: 'M20 12a8 8 0 11-2.3-5.7M20 4v5h-5', csv: 'M6 3h9l4 4v14H6zM9 13h6M9 17h6', box: 'M12 3l8 4.5v9L12 21l-8-4.5v-9zM12 12l8-4.5M12 12v9M12 12L4 7.5',
  eye: 'M2 12s4-7 10-7 10 7 10 7-4 7-10 7S2 12 2 12zM12 15a3 3 0 100-6 3 3 0 000 6', eyeOff: 'M3 3l18 18M10.6 6.1A9.8 9.8 0 0112 6c6 0 10 6 10 6a17 17 0 01-3.2 3.7M6.6 7.6A16 16 0 002 12s4 7 10 7a9.7 9.7 0 004-.9',
};
export function icon(name, size = 16) {
  const s = document.createElementNS('http://www.w3.org/2000/svg', 'svg');
  s.setAttribute('viewBox', '0 0 24 24'); s.setAttribute('width', size); s.setAttribute('height', size); s.setAttribute('aria-hidden', 'true');
  s.setAttribute('fill', name === 'play' || name === 'pause' || name === 'stop' ? 'currentColor' : 'none'); s.setAttribute('stroke', 'currentColor');
  s.setAttribute('stroke-width', '1.7'); s.setAttribute('stroke-linecap', 'round'); s.setAttribute('stroke-linejoin', 'round'); s.classList.add('ico');
  const p = document.createElementNS('http://www.w3.org/2000/svg', 'path'); p.setAttribute('d', P[name] || P.help); s.append(p); return s;
}
