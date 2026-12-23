// Entrance motion. Everything is visible without it, and it is skipped for
// anyone who prefers reduced motion.
import { gsap } from 'gsap';
import { ScrollTrigger } from 'gsap/ScrollTrigger';
import { DrawSVGPlugin } from 'gsap/DrawSVGPlugin';
import { SplitText } from 'gsap/SplitText';

gsap.registerPlugin(ScrollTrigger, DrawSVGPlugin, SplitText);

const media = gsap.matchMedia();
media.add('(prefers-reduced-motion: no-preference)', () => {
  const ease = 'power3.out';

  document.fonts.ready.then(() => {
    const title = document.querySelector('[data-split]');
    if (!title) return;
    const split = SplitText.create(title, { type: 'lines', mask: 'lines' });
    gsap.from(split.lines, { yPercent: 105, duration: 0.9, stagger: 0.09, ease });
  });

  if (document.querySelector('[data-reveal]')) gsap.set('[data-reveal]', { autoAlpha: 0, y: 24 });
  ScrollTrigger.batch('[data-reveal]', {
    start: 'top 90%',
    once: true,
    onEnter: (items) =>
      gsap.to(items, { autoAlpha: 1, y: 0, duration: 0.7, stagger: 0.08, ease, overwrite: true }),
  });

  for (const el of document.querySelectorAll<HTMLElement>('[data-count]')) {
    const to = Number(el.dataset.count);
    const state = { n: 0 };
    gsap.to(state, {
      n: to,
      duration: 1.4,
      ease,
      scrollTrigger: { trigger: el, start: 'top 95%', once: true },
      onUpdate: () => (el.textContent = Math.round(state.n).toLocaleString('en-US')),
    });
  }

  for (const svg of document.querySelectorAll('[data-draw]')) {
    gsap.from(svg.querySelectorAll('[data-stroke]'), {
      drawSVG: '0%',
      duration: 0.9,
      stagger: 0.07,
      ease: 'power2.inOut',
      scrollTrigger: { trigger: svg, start: 'top 80%', once: true },
    });
  }

  for (const bar of document.querySelectorAll('[data-grow]')) {
    gsap.from(bar, {
      scaleX: 0,
      transformOrigin: 'left',
      duration: 0.9,
      ease,
      scrollTrigger: { trigger: bar, start: 'top 95%', once: true },
    });
  }
});
