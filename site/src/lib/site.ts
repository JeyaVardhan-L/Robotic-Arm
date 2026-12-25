export const repo = 'https://github.com/JeyaVardhan-L/Robotic-Arm';
export const author = 'JeyaVardhan-L';
export const credit =
  'https://howtomechatronics.com/projects/diy-arduino-robot-arm-with-smartphone-control/';

export const pages = [
  { path: '', label: 'The arm' },
  { path: 'lab/', label: 'Sim lab' },
  { path: 'engineering/', label: 'Engineering' },
  { path: 'basics/', label: 'Basics' },
];

export function href(path: string): string {
  return `${import.meta.env.BASE_URL.replace(/\/$/, '')}/${path}`;
}
