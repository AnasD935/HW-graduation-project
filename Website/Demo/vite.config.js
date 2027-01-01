import react from '@vitejs/plugin-react'
import { defineConfig } from 'vite'
export default defineConfig({
  base: './',
  plugins: [react()],
  build: { assetsInlineLimit: 2000000, rolldownOptions: {output:{codeSplitting:false}} }
})
