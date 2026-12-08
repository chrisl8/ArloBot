import { StrictMode } from 'react';
import { createRoot } from 'react-dom/client';
import { createBrowserRouter, Navigate } from 'react-router';
import { RouterProvider } from 'react-router/dom';
import './index.css';
import { Layout } from './layout/Layout';
import { Diagnostics } from './screens/Diagnostics';
import { Placeholder } from './screens/Placeholder';

const router = createBrowserRouter([
  {
    element: <Layout />,
    children: [
      {
        path: '/drive',
        element: (
          <Placeholder
            title="Drive"
            text="The joystick and speed controls come in the next step, together with the real robot."
          />
        ),
      },
      {
        path: '/map',
        element: (
          <Placeholder
            title="Map"
            text="The live map, tap to navigate, waypoints and saved maps will be here."
          />
        ),
      },
      {
        path: '/tasks',
        element: (
          <Placeholder
            title="Tasks"
            text="Jobs such as patrols will be here, with their progress and a way to cancel them."
          />
        ),
      },
      { path: '/diagnostics', element: <Diagnostics /> },
      { path: '*', element: <Navigate to="/drive" replace /> },
    ],
  },
]);

const root = document.getElementById('root');
if (!root) {
  throw new Error('index.html has no #root');
}
createRoot(root).render(
  <StrictMode>
    <RouterProvider router={router} />
  </StrictMode>,
);
