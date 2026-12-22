export const pages = [
  { path: '', label: 'Home' },
  { path: 'story/', label: 'Build story' },
  { path: 'kinematics/', label: 'Kinematics' },
];

export function href(path: string): string {
  return `${import.meta.env.BASE_URL.replace(/\/$/, '')}/${path}`;
}
