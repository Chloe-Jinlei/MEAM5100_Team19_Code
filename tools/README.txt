WEB BUILD AND OFFLINE CHECKS

Regenerate the drive's compiled webpages:
  python tools/build_web_assets.py

app.html is a template. The generator inlines single_page.css and single_page.js,
extracts highPage/mission from the unchanged S3 headers, and gzip-compresses all
eight pages into Drive_ESP32_WROOM_ViveCube_S3Web/web_assets.h.

Run UI checks from this tools folder with Node.js and Microsoft Edge installed:
  npm install
  npm test

The test serves the actual compiled gzip assets on 127.0.0.1 with synthetic
fixtures. External browser requests are blocked. Commands go to the mock
server, never to a robot. It writes screenshots/ and single_page_validation.json.
PLAYWRIGHT_MODULE and SCREENSHOT_DIR can override the module and output paths.

Section screenshots hide the fixed navigation and STOP overlays only during
capture so they do not cover controls. Desktop/mobile homepage and full-page
screenshots retain those overlays. Application source is not modified for capture.
