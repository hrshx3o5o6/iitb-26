import react from '@vitejs/plugin-react'
import { defineConfig } from 'vite'

// base './' so the built dist/ works from any path (static hosting, a file share, an artifact).
export default defineConfig({
  plugins: [react()],
  base: './',
})
