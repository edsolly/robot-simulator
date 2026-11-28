/**
 * Browser file helpers: open-file dialogs and downloads. No framework code.
 */

export interface OpenFilesOptions {
  /** Comma-separated list for the input's `accept` attribute. */
  accept?: string;
  multiple?: boolean;
  /** Pick a whole folder (Chromium, Firefox and Safari support `webkitdirectory`). */
  directory?: boolean;
}

/**
 * Shows the native file picker and resolves with the chosen files, or an
 * empty array when the dialog is cancelled.
 */
export function openFiles(options: OpenFilesOptions = {}): Promise<File[]> {
  return new Promise((resolve) => {
    const input = document.createElement('input');
    input.type = 'file';
    if (options.accept) input.accept = options.accept;
    input.multiple = options.multiple ?? false;
    if (options.directory) {
      input.setAttribute('webkitdirectory', '');
      input.setAttribute('directory', '');
    }
    input.style.display = 'none';
    let settled = false;
    const finish = (files: File[]) => {
      if (settled) return;
      settled = true;
      input.remove();
      resolve(files);
    };
    input.addEventListener('change', () => finish(Array.from(input.files ?? [])));
    input.addEventListener('cancel', () => finish([]));
    document.body.appendChild(input);
    input.click();
  });
}

/** Opens a single file and returns its name and text, or null when cancelled. */
export async function openTextFile(accept: string): Promise<{ name: string; text: string } | null> {
  const [file] = await openFiles({ accept });
  if (!file) return null;
  return { name: file.name, text: await file.text() };
}

/** Path of a picked file relative to the chosen folder (or its bare name). */
export function relativePath(file: File): string {
  const rel = file.webkitRelativePath;
  return (rel && rel.length > 0 ? rel : file.name).replace(/\\/g, '/');
}

function triggerDownload(href: string, filename: string): void {
  const a = document.createElement('a');
  a.href = href;
  a.download = filename;
  a.rel = 'noopener';
  a.style.display = 'none';
  document.body.appendChild(a);
  a.click();
  a.remove();
}

export function downloadBlob(blob: Blob, filename: string): void {
  const url = URL.createObjectURL(blob);
  triggerDownload(url, filename);
  // Give the browser time to start the download before releasing the URL.
  window.setTimeout(() => URL.revokeObjectURL(url), 10_000);
}

export function downloadText(text: string, filename: string, mime = 'text/plain'): void {
  downloadBlob(new Blob([text], { type: `${mime};charset=utf-8` }), filename);
}

export function downloadDataUrl(dataUrl: string, filename: string): void {
  triggerDownload(dataUrl, filename);
}

/** Turns a free-text name into a safe file stem ("My Program #2" → "my-program-2"). */
export function fileStem(name: string, fallback = 'untitled'): string {
  const stem = name
    .toLowerCase()
    .replace(/[^a-z0-9]+/g, '-')
    .replace(/^-+|-+$/g, '')
    .slice(0, 60);
  return stem.length > 0 ? stem : fallback;
}

/** Local timestamp suitable for file names, e.g. 20260131-142501. */
export function timestamp(date = new Date()): string {
  const p = (n: number) => String(n).padStart(2, '0');
  return (
    `${date.getFullYear()}${p(date.getMonth() + 1)}${p(date.getDate())}-` +
    `${p(date.getHours())}${p(date.getMinutes())}${p(date.getSeconds())}`
  );
}
