/**
 * One global tooltip for every element carrying `data-tip`. Rendered in a
 * fixed layer so tooltips are never clipped by scrolling panels.
 */
import { useEffect, useRef, useState } from 'react';

interface TipState {
  text: string;
  x: number;
  y: number;
  placement: 'top' | 'bottom';
}

const SHOW_DELAY_MS = 450;

export function TooltipLayer() {
  const [tip, setTip] = useState<TipState | null>(null);
  const timer = useRef<number | undefined>(undefined);
  const current = useRef<Element | null>(null);

  useEffect(() => {
    const hide = () => {
      window.clearTimeout(timer.current);
      current.current = null;
      setTip(null);
    };
    const show = (el: Element, immediate: boolean) => {
      const text = el.getAttribute('data-tip');
      if (!text) return;
      window.clearTimeout(timer.current);
      current.current = el;
      const place = () => {
        if (current.current !== el || !el.isConnected) return;
        const r = el.getBoundingClientRect();
        const placement = r.top < 60 ? 'bottom' : 'top';
        const x = Math.max(80, Math.min(window.innerWidth - 80, r.left + r.width / 2));
        setTip({ text, x, y: placement === 'top' ? r.top - 6 : r.bottom + 6, placement });
      };
      if (immediate) place();
      else timer.current = window.setTimeout(place, SHOW_DELAY_MS);
    };
    const onOver = (e: PointerEvent) => {
      if (e.pointerType === 'touch') return;
      const el = (e.target as Element | null)?.closest?.('[data-tip]') ?? null;
      if (el === current.current) return;
      if (!el) hide();
      else show(el, false);
    };
    const onFocus = (e: FocusEvent) => {
      const target = e.target as Element | null;
      if (!target?.matches?.(':focus-visible')) return;
      const el = target.closest('[data-tip]');
      if (el) show(el, false);
    };
    document.addEventListener('pointerover', onOver);
    document.addEventListener('pointerdown', hide, true);
    document.addEventListener('focusin', onFocus);
    document.addEventListener('focusout', hide);
    window.addEventListener('scroll', hide, true);
    window.addEventListener('keydown', hide, true);
    return () => {
      document.removeEventListener('pointerover', onOver);
      document.removeEventListener('pointerdown', hide, true);
      document.removeEventListener('focusin', onFocus);
      document.removeEventListener('focusout', hide);
      window.removeEventListener('scroll', hide, true);
      window.removeEventListener('keydown', hide, true);
      window.clearTimeout(timer.current);
    };
  }, []);

  if (!tip) return null;
  return (
    <div
      className={`tooltip tooltip-${tip.placement}`}
      role="tooltip"
      style={{ left: tip.x, top: tip.y }}
    >
      {tip.text}
    </div>
  );
}
