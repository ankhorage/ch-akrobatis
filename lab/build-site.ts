import { copyFile, mkdir, readdir } from 'node:fs/promises';
import { resolve, dirname } from 'node:path';
import { fileURLToPath } from 'node:url';

const lab = dirname(fileURLToPath(import.meta.url));
const root = resolve(lab, '..');
const dist = resolve(root, 'dist');
await mkdir(resolve(dist, 'lab'), { recursive: true });
// Preserve the existing static site's root public assets, unchanged.
for (const entry of await readdir(root, { withFileTypes: true })) {
  if (
    entry.isFile() &&
    !entry.name.startsWith('.') &&
    /\.(html|css|js|gif|svg|png|jpe?g|webp|avif|ico|txt|woff2?)$/i.test(entry.name)
  ) {
    await copyFile(resolve(root, entry.name), resolve(dist, entry.name));
  }
}
for (const name of ['index.html', 'style.css']) {
  await copyFile(resolve(lab, name), resolve(dist, 'lab', name));
}
