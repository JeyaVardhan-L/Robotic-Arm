// The guide's figures: steppers you can walk through. Without script every step is shown.
const bar = document.querySelector('.bar')!;
addEventListener('scroll', () => bar.classList.toggle('scrolled', scrollY > 4), { passive: true });

for (const figure of document.querySelectorAll<HTMLElement>('[data-stepper]')) {
  const panels = [...figure.querySelectorAll<HTMLElement>('[data-step]')];
  const boxes = [...figure.querySelectorAll<SVGGElement>('[data-box]')];
  const tabs = [...figure.querySelectorAll<HTMLButtonElement>('[data-tab]')];
  const prev = figure.querySelector<HTMLButtonElement>('[data-prev]');
  const next = figure.querySelector<HTMLButtonElement>('[data-next]');
  const count = figure.querySelector('[data-count]');
  let at = 0;
  const show = (i: number) => {
    at = Math.max(0, Math.min(panels.length - 1, i));
    panels.forEach((p, n) => (p.hidden = n !== at));
    boxes.forEach((b, n) => b.setAttribute('aria-current', n === at ? 'step' : 'false'));
    tabs.forEach((t, n) => t.setAttribute('aria-pressed', String(n === at)));
    if (count) count.textContent = `${at + 1} / ${panels.length}`;
    if (prev) prev.disabled = at === 0;
    if (next) next.disabled = at === panels.length - 1;
  };
  prev?.addEventListener('click', () => show(at - 1));
  next?.addEventListener('click', () => show(at + 1));
  tabs.forEach((t, n) => t.addEventListener('click', () => show(n)));
  boxes.forEach((b, n) => {
    b.addEventListener('click', () => show(n));
    b.addEventListener('keydown', (e) => {
      if (e.key !== 'Enter' && e.key !== ' ') return;
      e.preventDefault();
      show(n);
    });
  });
  figure.querySelector<HTMLElement>('[data-controls]')!.hidden = false;
  show(0);
}
