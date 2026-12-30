import { createRoot } from 'react-dom/client';
import { App } from './App';
import { StudioProvider } from './store/StudioContext';
import { StudioStore } from './store/StudioStore';
import { defaultRobotWsUrl } from './transport/RobotTransport';
import './index.css';

function initialConnection(): { kind: 'mock' | 'robot'; robotUrl: string } {
  const params = new URLSearchParams(window.location.search);
  const robotUrl = defaultRobotWsUrl(window.location.search, window.location.hostname);
  const host = window.location.hostname;
  const isLocal = host === 'localhost' || host === '127.0.0.1' || host === '::1' || host === '[::1]';
  const forcedMock = params.get('mock') === '1' || params.get('mock') === 'true';
  const forcedRobot = params.get('mock') === '0' || params.get('mock') === 'false' || params.has('ws');
  if (forcedMock) return { kind: 'mock', robotUrl };
  if (forcedRobot) return { kind: 'robot', robotUrl };
  return { kind: isLocal ? 'mock' : 'robot', robotUrl };
}

const connection = initialConnection();
const store = new StudioStore({ initialKind: connection.kind, robotUrl: connection.robotUrl });
void store.start();

createRoot(document.getElementById('root')!).render(
  <StudioProvider store={store}>
    <App />
  </StudioProvider>,
);
