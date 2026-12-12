import { StrictMode } from 'react';
import { createRoot } from 'react-dom/client';
import App from './App';
import { EditorProvider } from './store/editor';
import './index.css';

const host = document.getElementById('root');
if (host === null) {
  throw new Error('#root not found in index.html');
}

createRoot(host).render(
  <StrictMode>
    <EditorProvider>
      <App />
    </EditorProvider>
  </StrictMode>,
);
