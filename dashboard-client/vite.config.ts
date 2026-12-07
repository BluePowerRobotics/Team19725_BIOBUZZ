import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';
import svgr from 'vite-plugin-svgr';
import path from 'path';

export default defineConfig({
  base: '/dash/',
  plugins: [react(), svgr()],
  resolve: {
    alias: {
      '@': path.resolve(__dirname, './src'),
    },
  },
  define: {
    // 构建时刻（本地时间）注入页面右上角：用来判断机器人里跑的是不是最新构建。
    __FLYWHEEL_BUILD__: JSON.stringify(
      `${String(new Date().getMonth() + 1).padStart(2, '0')}-${String(
        new Date().getDate(),
      ).padStart(2, '0')} ${String(new Date().getHours()).padStart(
        2,
        '0',
      )}:${String(new Date().getMinutes()).padStart(2, '0')}`,
    ),
  },
});
