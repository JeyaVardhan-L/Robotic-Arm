export const pages = [
  { path: '', label: 'Home' },
  { path: 'story/', label: 'Build story' },
];

export function href(path: string): string {
  return `${import.meta.env.BASE_URL.replace(/\/$/, '')}/${path}`;
}
