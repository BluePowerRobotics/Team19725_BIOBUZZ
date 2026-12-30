import { createContext, useContext, useSyncExternalStore, type ReactNode } from 'react';
import type { StudioState, StudioStore } from './StudioStore';

const StudioStoreContext = createContext<StudioStore | null>(null);

export function StudioProvider({ store, children }: { store: StudioStore; children: ReactNode }) {
  return <StudioStoreContext.Provider value={store}>{children}</StudioStoreContext.Provider>;
}

export function useStudioStore(): StudioStore {
  const store = useContext(StudioStoreContext);
  if (!store) throw new Error('StudioProvider is missing');
  return store;
}

export function useStudio(): StudioState {
  const store = useStudioStore();
  return useSyncExternalStore(store.subscribe, store.getSnapshot, store.getSnapshot);
}
