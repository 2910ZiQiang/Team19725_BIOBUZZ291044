import { defineConfig, Plugin } from 'vite';
import react from '@vitejs/plugin-react';
import svgr from 'vite-plugin-svgr';
import path from 'path';

/**
 * 构建时刻，精确到秒，格式 `YYYY-MM-DD HH:MM:SS`（本地时间）。
 *
 * 以前只到分钟、且没有年份，同一分钟内连打两次包会显示成同一个「版本」，无法判断
 * 浏览器上看到的是不是最新那次构建。带上年份和秒后，界面右上角的标签可以直接和
 * `gradlew assembleDebug` 的时间对照。
 */
function buildStamp(): string {
  const d = new Date();
  const p = (n: number) => String(n).padStart(2, '0');
  return `${d.getFullYear()}-${p(d.getMonth() + 1)}-${p(d.getDate())} ${p(
    d.getHours(),
  )}:${p(d.getMinutes())}:${p(d.getSeconds())}`;
}

const BUILD_STAMP = buildStamp();

/**
 * 把构建时刻写进 index.html 的 <meta>。
 *
 * 页面上显示的版本标签由 JS 渲染，要先拿到 index.html → 再加载 js 才看得到；
 * 而「浏览器是不是拿到了最新的 index.html」恰恰是缓存问题的第一现场。放一个
 * meta 进去后，在浏览器里直接「查看网页源代码」就能一眼判定：里面的时刻是不是
 * 这次构建的时刻。不是 → 拿到的还是缓存里的旧 index.html。
 */
function buildStampMeta(): Plugin {
  return {
    name: 'dash-build-stamp-meta',
    transformIndexHtml(html) {
      // 按 </head> 前那一行的缩进对齐插入，保证产物 html 排版整齐。
      return html.replace(
        /^([ \t]*)<\/head>/m,
        `$1  <meta name="dash-build" content="${BUILD_STAMP}" />\n$1</head>`,
      );
    },
  };
}

export default defineConfig({
  base: '/dash/',
  plugins: [react(), svgr(), buildStampMeta()],
  resolve: {
    alias: {
      '@': path.resolve(__dirname, './src'),
    },
  },
  define: {
    // 构建时刻（本地时间）注入页面右上角：用来判断机器人里跑的是不是最新构建。
    __FLYWHEEL_BUILD__: JSON.stringify(BUILD_STAMP),
  },
});
