// Copyright (C) 2026 Garrett Brown
// This file is part of OASIS - https://github.com/eigendude/OASIS
// SPDX-License-Identifier: Apache-2.0
const { chromium } = require("playwright-core");
const assert = require("node:assert/strict");
const { pathToFileURL } = require("node:url");
const path = require("node:path");

(async () => {
  const browser = await chromium.launch({ executablePath: process.env.CHROMIUM, args: ["--disable-background-networking",
    "--disable-sync", "--host-resolver-rules=MAP * ~NOTFOUND"] });
  try {
    const page = await browser.newPage({ offline: true, viewport: {width: 1170, height: 1230} });
    const errors = [];
    page.on("pageerror", error => errors.push(error.message));
    const root = process.argv[2];
    await page.goto(pathToFileURL(path.join(root, "index.html")).href);
    assert.deepEqual(errors, []);
    assert.equal(await page.locator("#site option").count(), 25);
    assert.match(await page.innerText("#miss"), /0.283/);
    await page.screenshot({ path: path.join(root,"view.png"), fullPage:true });
    assert.match(await page.innerText("#loadRead"), /2.079/);
    await page.click("#baseLoad");
    assert.match(await page.innerText("#loadRead"), /3.595/);
    await page.locator("#rise").fill("200");
    assert.match(await page.innerText("#loadReason"), /reuse/);
    await page.click("#sleeperLoad");
    const camera = await page.innerText("#wall");
    await page.click("#rail");
    assert.notEqual(camera, await page.innerText("#wall"));
    assert.match(await page.innerText("#verdict"), /0 \/ 45/);
    await page.click("#light");
    await page.click("#pos");
    assert.match(await page.innerText("#verdict"), /Retired on pair 1/);
    await page.selectOption("#route", {index: 1});
    await page.evaluate(() => {
      for (const option of document.querySelectorAll("#site option")) {
        const dropdown = document.getElementById("site");
        dropdown.value = option.value;
        dropdown.onchange();
        for (const index of [1, 23, 45]) {
          const slider = document.getElementById("frame");
          slider.value = index;
          slider.oninput();
          if (/undefined|NaN/.test(document.body.innerText)) throw Error(option.value);
        }
      }
    });
    await page.selectOption("#design","5");
    assert.match(await page.innerText("#designLine"), /8 placements/);
    await page.setViewportSize({width: 375, height: 890});
    assert.equal(await page.evaluate(() => document.body.scrollWidth),375);
    assert.deepEqual(errors, []);
    console.log("25 blocks, both paths, scenarios and mobile width verified");
  } finally {
    await browser.close();
  }
})().catch(error => { console.error(error); process.exitCode = 1; });
