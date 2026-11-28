/** Small, dependency-free form controls shared by every panel. */
import { useId, useState } from 'react';
import type { ButtonHTMLAttributes, KeyboardEvent, ReactNode, Ref } from 'react';
import { fmt } from '../format';
import { Icon } from './Icon';
import type { IconName } from './Icon';

type ButtonVariant = 'default' | 'primary' | 'ghost' | 'danger';

export interface ButtonProps extends ButtonHTMLAttributes<HTMLButtonElement> {
  icon?: IconName;
  variant?: ButtonVariant;
  size?: 'sm' | 'md';
  /** Tooltip text; shown by the global tooltip layer. */
  tip?: string;
  active?: boolean;
  ref?: Ref<HTMLButtonElement>;
}

export function Button({
  icon,
  variant = 'default',
  size = 'md',
  tip,
  active,
  className,
  children,
  type = 'button',
  ...rest
}: ButtonProps) {
  const cls = ['btn', `btn-${variant}`, `btn-${size}`, active ? 'is-active' : '', className ?? '']
    .filter(Boolean)
    .join(' ');
  return (
    <button type={type} className={cls} data-tip={tip} {...rest}>
      {icon && <Icon name={icon} size={size === 'sm' ? 13 : 15} />}
      {children !== undefined && children !== null && <span>{children}</span>}
    </button>
  );
}

export interface IconButtonProps extends Omit<ButtonProps, 'children' | 'icon'> {
  icon: IconName;
  /** Accessible name (also the default tooltip). */
  label: string;
}

export function IconButton({ icon, label, tip, className, ...rest }: IconButtonProps) {
  return (
    <Button
      icon={icon}
      aria-label={label}
      tip={tip ?? label}
      className={`btn-icon ${className ?? ''}`}
      {...rest}
    />
  );
}

// ---------------------------------------------------------------------------

function parseNumber(text: string): number {
  const cleaned = text.trim().replace(/,/g, '.').replace(/[−–]/g, '-');
  return cleaned === '' ? NaN : Number(cleaned);
}

export interface NumberFieldProps {
  /** Value in display units. */
  value: number;
  onCommit: (value: number) => void;
  /** Accessible label. */
  label: string;
  unit?: string;
  step?: number;
  min?: number;
  max?: number;
  digits?: number;
  disabled?: boolean;
  className?: string;
  tip?: string;
  /** Visual state used for limit warnings. */
  tone?: 'normal' | 'warn' | 'danger';
  id?: string;
}

/**
 * Numeric text input that commits on Enter/blur, reverts on Escape and steps
 * with ↑/↓ (Shift ×10, Alt ×0.1). While unfocused it mirrors `value`.
 */
export function NumberField({
  value,
  onCommit,
  label,
  unit,
  step = 1,
  min,
  max,
  digits = 2,
  disabled,
  className,
  tip,
  tone = 'normal',
  id,
}: NumberFieldProps) {
  const [draft, setDraft] = useState<string | null>(null);
  const clamp = (v: number) =>
    Math.min(max ?? Infinity, Math.max(min ?? -Infinity, Number.isFinite(v) ? v : 0));

  const commit = (text: string) => {
    const v = parseNumber(text);
    if (Number.isFinite(v)) {
      const next = clamp(v);
      if (next !== value) onCommit(next);
    }
    setDraft(null);
  };

  const onKeyDown = (e: KeyboardEvent<HTMLInputElement>) => {
    if (e.key === 'Enter') {
      commit(e.currentTarget.value);
      e.currentTarget.select();
    } else if (e.key === 'Escape') {
      setDraft(null);
      e.currentTarget.blur();
    } else if (e.key === 'ArrowUp' || e.key === 'ArrowDown') {
      e.preventDefault();
      const base = parseNumber(draft ?? String(value));
      const mult = e.shiftKey ? 10 : e.altKey ? 0.1 : 1;
      const next = clamp(
        (Number.isFinite(base) ? base : value) + (e.key === 'ArrowUp' ? 1 : -1) * step * mult,
      );
      onCommit(next);
      setDraft(fmt(next, digits));
    }
  };

  return (
    <label
      className={`numfield tone-${tone} ${disabled ? 'is-disabled' : ''} ${className ?? ''}`}
      data-tip={tip}
    >
      <input
        id={id}
        type="text"
        inputMode="decimal"
        spellCheck={false}
        autoComplete="off"
        aria-label={label}
        disabled={disabled}
        value={draft ?? fmt(value, digits)}
        onFocus={(e) => {
          setDraft(fmt(value, digits));
          const el = e.currentTarget;
          requestAnimationFrame(() => el.select());
        }}
        onChange={(e) => setDraft(e.target.value)}
        onBlur={(e) => commit(e.currentTarget.value)}
        onKeyDown={onKeyDown}
      />
      {unit && <span className="numfield-unit">{unit}</span>}
    </label>
  );
}

// ---------------------------------------------------------------------------

export function TextField({
  value,
  onCommit,
  label,
  placeholder,
  disabled,
  className,
  monospace,
}: {
  value: string;
  onCommit: (value: string) => void;
  label: string;
  placeholder?: string;
  disabled?: boolean;
  className?: string;
  monospace?: boolean;
}) {
  const [draft, setDraft] = useState<string | null>(null);
  const commit = (text: string) => {
    if (text !== value) onCommit(text);
    setDraft(null);
  };
  return (
    <input
      className={`textfield ${monospace ? 'mono' : ''} ${className ?? ''}`}
      type="text"
      aria-label={label}
      placeholder={placeholder}
      disabled={disabled}
      spellCheck={false}
      value={draft ?? value}
      onChange={(e) => setDraft(e.target.value)}
      onBlur={(e) => commit(e.currentTarget.value)}
      onKeyDown={(e) => {
        if (e.key === 'Enter') commit(e.currentTarget.value);
        else if (e.key === 'Escape') {
          setDraft(null);
          e.currentTarget.blur();
        }
      }}
    />
  );
}

// ---------------------------------------------------------------------------

export function Toggle({
  checked,
  onChange,
  label,
  hint,
  disabled,
  tip,
}: {
  checked: boolean;
  onChange: (checked: boolean) => void;
  label: ReactNode;
  hint?: ReactNode;
  disabled?: boolean;
  tip?: string;
}) {
  const id = useId();
  return (
    <div className={`toggle-row ${disabled ? 'is-disabled' : ''}`} data-tip={tip}>
      <label htmlFor={id} className="toggle-label">
        <span>{label}</span>
        {hint && <span className="toggle-hint">{hint}</span>}
      </label>
      <button
        id={id}
        type="button"
        role="switch"
        aria-checked={checked}
        disabled={disabled}
        className={`switch ${checked ? 'is-on' : ''}`}
        onClick={() => onChange(!checked)}
      >
        <span className="switch-thumb" />
      </button>
    </div>
  );
}

// ---------------------------------------------------------------------------

export interface SegmentOption<T extends string> {
  value: T;
  label: ReactNode;
  tip?: string;
  disabled?: boolean;
  icon?: IconName;
}

export function Segmented<T extends string>({
  value,
  options,
  onChange,
  label,
  size = 'md',
  className,
}: {
  value: T;
  options: SegmentOption<T>[];
  onChange: (value: T) => void;
  label: string;
  size?: 'sm' | 'md';
  className?: string;
}) {
  return (
    <div
      className={`segmented segmented-${size} ${className ?? ''}`}
      role="radiogroup"
      aria-label={label}
    >
      {options.map((o) => (
        <button
          key={o.value}
          type="button"
          role="radio"
          aria-checked={o.value === value}
          className={o.value === value ? 'is-active' : ''}
          disabled={o.disabled}
          data-tip={o.tip}
          onClick={() => onChange(o.value)}
        >
          {o.icon && <Icon name={o.icon} size={13} />}
          {o.label}
        </button>
      ))}
    </div>
  );
}

// ---------------------------------------------------------------------------

export function Select<T extends string>({
  value,
  options,
  onChange,
  label,
  className,
  disabled,
}: {
  value: T;
  options: { value: T; label: string; group?: string }[];
  onChange: (value: T) => void;
  label: string;
  className?: string;
  disabled?: boolean;
}) {
  const groups = new Map<string, { value: T; label: string }[]>();
  for (const o of options) {
    const g = o.group ?? '';
    groups.set(g, [...(groups.get(g) ?? []), o]);
  }
  return (
    <div className={`select ${className ?? ''}`}>
      <select
        aria-label={label}
        value={value}
        disabled={disabled}
        onChange={(e) => onChange(e.target.value as T)}
      >
        {[...groups.entries()].map(([g, opts]) =>
          g ? (
            <optgroup key={g} label={g}>
              {opts.map((o) => (
                <option key={o.value} value={o.value}>
                  {o.label}
                </option>
              ))}
            </optgroup>
          ) : (
            opts.map((o) => (
              <option key={o.value} value={o.value}>
                {o.label}
              </option>
            ))
          ),
        )}
      </select>
      <Icon name="chevronDown" size={13} className="select-chevron" />
    </div>
  );
}

// ---------------------------------------------------------------------------

export function Badge({
  tone = 'neutral',
  children,
  icon,
  tip,
}: {
  tone?: 'neutral' | 'ok' | 'warn' | 'danger' | 'accent';
  children: ReactNode;
  icon?: IconName;
  tip?: string;
}) {
  return (
    <span className={`badge badge-${tone}`} data-tip={tip}>
      {icon && <Icon name={icon} size={11} />}
      {children}
    </span>
  );
}

/** Label + control row. */
export function Field({
  label,
  children,
  htmlFor,
}: {
  label: ReactNode;
  children: ReactNode;
  htmlFor?: string;
}) {
  return (
    <div className="field">
      <label className="field-label" htmlFor={htmlFor}>
        {label}
      </label>
      <div className="field-control">{children}</div>
    </div>
  );
}

export function Empty({ children }: { children: ReactNode }) {
  return <div className="empty">{children}</div>;
}
