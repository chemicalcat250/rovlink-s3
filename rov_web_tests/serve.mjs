import { createServer } from "node:http";
import { createReadStream } from "node:fs";
import { stat } from "node:fs/promises";

const port = Number(process.argv[2] || 8765);
if (!Number.isInteger(port) || port < 1 || port > 65535) {
  throw new Error("端口应在 1～65535 范围内");
}
const types = new Map([
  ["html", "text/html; charset=utf-8"],
  ["js", "text/javascript; charset=utf-8"],
  ["css", "text/css; charset=utf-8"],
  ["txt", "text/plain; charset=utf-8"],
]);
const files = /^\/(?:index|vehicle|motors|telemetry|imu|depth|ultrasonic)\.html$|^\/assets\/[a-z-]+\.(?:js|css)$/;
const vendorFiles = new Set(["echarts.min.js", "three.min.js", "echarts-LICENSE.txt", "echarts-NOTICE.txt", "three-LICENSE.txt"]
  .map((file) => `/assets/vendor/${file}`));
const server = createServer(async (request, response) => {
  const path = request.url.split("?")[0];
  const name = path === "/" ? "/index.html" : path;
  if (!["GET", "HEAD"].includes(request.method)) {
    response.writeHead(405, { Allow: "GET, HEAD" }).end();
    return;
  }
  if (!files.test(name) && !vendorFiles.has(name)) {
    response.writeHead(404).end();
    return;
  }
  const file = new URL(`.${name}`, import.meta.url);
  let bytes;
  try {
    bytes = await stat(file);
  } catch {
    response.writeHead(404).end();
    return;
  }
  response.writeHead(200, {
    "Content-Type": types.get(name.split(".").at(-1)),
    "Content-Length": bytes.size,
    "Cache-Control": "no-store",
  });
  if (request.method === "HEAD") response.end();
  else createReadStream(file).on("error", () => response.destroy()).pipe(response);
});

server.listen(port, "127.0.0.1", () => {
  console.log(`水下机器人测试页  http://127.0.0.1:${port}/`);
});
