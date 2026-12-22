#!/usr/bin/env node
// Print an HTML report to PDF: print_pdf.mjs <in.html> <out.pdf>. Needs Playwright.
import { createRequire } from 'node:module';
import { resolve } from 'node:path';
import { pathToFileURL } from 'node:url';

const { chromium } = createRequire(import.meta.url)('playwright');
const [input, output] = process.argv.slice(2);
if (!output) { console.error('usage: print_pdf.mjs <in.html> <out.pdf>'); process.exit(2); }
const browser = await chromium.launch();
const page = await browser.newPage();
await page.goto(pathToFileURL(resolve(input)).href, { waitUntil: 'load' });
await page.evaluate(() => document.fonts.ready);
const spill = await page.evaluate(() => [...document.querySelectorAll('section')].map((s) => {
  const foot = s.querySelector('.foot').getBoundingClientRect().top;
  return Math.max(...[...s.children].filter((e) => !e.matches('.foot')).map((e) => e.getBoundingClientRect().bottom)) - foot;
}));
console.log('content past the footer (px):', spill.map((v) => Math.round(v)).join(' '));
await page.pdf({ path: output, preferCSSPageSize: true, printBackground: true });
await browser.close();
if (spill.some((v) => v > 0)) process.exit(1);
