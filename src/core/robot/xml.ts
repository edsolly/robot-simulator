/**
 * Minimal XML element tree. Uses the platform DOMParser when available (the
 * browser) and otherwise a small built-in parser that handles elements,
 * attributes, comments, processing instructions, DOCTYPE and CDATA — enough
 * for URDF files.
 */

export interface XmlElement {
  name: string;
  attrs: Record<string, string>;
  children: XmlElement[];
}

export class XmlParseError extends Error {
  override name = 'XmlParseError';
}

const ENTITIES: Record<string, string> = {
  lt: '<',
  gt: '>',
  amp: '&',
  quot: '"',
  apos: "'",
};

const decode = (s: string) =>
  s.replace(/&(#x[0-9a-fA-F]+|#[0-9]+|[a-zA-Z]+);/g, (m, e: string) => {
    if (e.startsWith('#x')) return String.fromCodePoint(parseInt(e.slice(2), 16));
    if (e.startsWith('#')) return String.fromCodePoint(parseInt(e.slice(1), 10));
    return ENTITIES[e] ?? m;
  });

/** Built-in parser (no text content is retained). */
export const parseXmlFallback = (text: string): XmlElement => {
  let i = 0;
  const len = text.length;
  const stack: XmlElement[] = [];
  let root: XmlElement | null = null;
  const lineAt = (pos: number) => text.slice(0, pos).split('\n').length;
  const fail = (msg: string): never => {
    throw new XmlParseError(`${msg} (line ${lineAt(i)})`);
  };
  while (i < len) {
    const lt = text.indexOf('<', i);
    if (lt < 0) break;
    i = lt;
    if (text.startsWith('<!--', i)) {
      const end = text.indexOf('-->', i + 4);
      if (end < 0) fail('Unterminated comment');
      i = end + 3;
    } else if (text.startsWith('<?', i)) {
      const end = text.indexOf('?>', i + 2);
      if (end < 0) fail('Unterminated processing instruction');
      i = end + 2;
    } else if (text.startsWith('<![CDATA[', i)) {
      const end = text.indexOf(']]>', i + 9);
      if (end < 0) fail('Unterminated CDATA section');
      i = end + 3;
    } else if (text.startsWith('<!', i)) {
      // DOCTYPE (possibly with an internal subset in brackets).
      let depth = 0;
      let j = i + 2;
      for (; j < len; j++) {
        const c = text[j];
        if (c === '[') depth++;
        else if (c === ']') depth--;
        else if (c === '>' && depth <= 0) break;
      }
      i = j + 1;
    } else if (text.startsWith('</', i)) {
      const end = text.indexOf('>', i);
      if (end < 0) fail('Unterminated closing tag');
      const name = text.slice(i + 2, end).trim();
      const open = stack.pop();
      if (!open || open.name !== name) fail(`Mismatched closing tag </${name}>`);
      i = end + 1;
    } else {
      i++;
      const nameMatch = /^[A-Za-z_:][-A-Za-z0-9_:.]*/.exec(text.slice(i, i + 200));
      if (!nameMatch) fail('Invalid tag name');
      const el: XmlElement = { name: nameMatch![0], attrs: {}, children: [] };
      i += nameMatch![0].length;
      const attrRe = /\s*([A-Za-z_:][-A-Za-z0-9_:.]*)\s*=\s*("([^"]*)"|'([^']*)')/y;
      let selfClosing = false;
      for (;;) {
        while (i < len && /\s/.test(text[i]!)) i++;
        if (i >= len) fail(`Unterminated tag <${el.name}>`);
        if (text[i] === '/' && text[i + 1] === '>') {
          selfClosing = true;
          i += 2;
          break;
        }
        if (text[i] === '>') {
          i++;
          break;
        }
        attrRe.lastIndex = i;
        const m = attrRe.exec(text);
        if (!m) fail(`Malformed attribute in <${el.name}>`);
        el.attrs[m![1]!] = decode(m![3] ?? m![4] ?? '');
        i = attrRe.lastIndex;
      }
      const parent = stack[stack.length - 1];
      if (parent) parent.children.push(el);
      else if (root) fail('Multiple root elements');
      else root = el;
      if (!selfClosing) stack.push(el);
    }
  }
  if (stack.length > 0) fail(`Unclosed element <${stack[stack.length - 1]!.name}>`);
  if (!root) throw new XmlParseError('No root element');
  return root;
};

interface DomElementLike {
  tagName: string;
  attributes: ArrayLike<{ name: string; value: string }>;
  children: ArrayLike<DomElementLike>;
}

const fromDom = (el: DomElementLike): XmlElement => {
  const attrs: Record<string, string> = {};
  for (let k = 0; k < el.attributes.length; k++) {
    const a = el.attributes[k]!;
    attrs[a.name] = a.value;
  }
  const children: XmlElement[] = [];
  for (let k = 0; k < el.children.length; k++) children.push(fromDom(el.children[k]!));
  return { name: el.tagName, attrs, children };
};

/** Parses XML text into an element tree. */
export const parseXml = (text: string): XmlElement => {
  if (typeof DOMParser !== 'undefined') {
    const doc = new DOMParser().parseFromString(text, 'application/xml');
    const err = doc.getElementsByTagName('parsererror')[0];
    if (err)
      throw new XmlParseError(`Invalid XML: ${err.textContent?.trim().split('\n')[0] ?? ''}`);
    const root = doc.documentElement;
    if (!root) throw new XmlParseError('No root element');
    return fromDom(root as unknown as DomElementLike);
  }
  return parseXmlFallback(text);
};

export const childrenNamed = (el: XmlElement, name: string): XmlElement[] =>
  el.children.filter((c) => c.name === name);

export const childNamed = (el: XmlElement, name: string): XmlElement | undefined =>
  el.children.find((c) => c.name === name);
