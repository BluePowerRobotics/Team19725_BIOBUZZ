import { defineConfig } from 'vite';
import react from '@vitejs/plugin-react';

/** 构建时间戳：`YYYY-MM-DD HH:MM:SS`（注入 `__BUILD_STAMP__`） */
function buildStamp(): string {
  const d = new Date();
  const p = (n: number): string => String(n).padStart(2, '0');
  return `${d.getFullYear()}-${p(d.getMonth() + 1)}-${p(d.getDate())} ${p(d.getHours())}:${p(d.getMinutes())}:${p(d.getSeconds())}`;
}

// https://vitejs.dev/config/
export default defineConfig({
  // 部署在机器人 8080 的 /auto/ 路径下
  base: '/auto/',
  plugins: [react()],
  define: {
    // 值必须是 JSON 序列化后的字面量
    __BUILD_STAMP__: JSON.stringify(buildStamp()),
  },
  server: {
    port: 5273,
    strictPort: true,
    host: true,
  },
  preview: {
    port: 5273,
    strictPort: true,
  },
  build: {
    outDir: 'dist',
    emptyOutDir: true,
    sourcemap: false,
    target: 'es2020',
    // 单文件产物体积可控；机器人本地伺服不需要拆太碎
    chunkSizeWarningLimit: 900,
  },
});
