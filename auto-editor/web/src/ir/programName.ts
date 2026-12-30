/** Mirror of ProgramStore.validateName. */
export function validateProgramName(name: unknown): { ok: true; name: string } | { ok: false; error: string } {
  if (typeof name !== 'string' || name.length === 0) return { ok: false, error: 'program name required' };
  if (name.length > 64) return { ok: false, error: 'program name too long' };
  for (const ch of name) {
    if (!/[A-Za-z0-9_.-]/.test(ch)) {
      return { ok: false, error: `invalid character in program name: ${ch}` };
    }
  }
  if (name.startsWith('.') || name.includes('..')) return { ok: false, error: 'invalid program name' };
  return { ok: true, name };
}
