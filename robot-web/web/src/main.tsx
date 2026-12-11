import { StrictMode } from 'react';
import { createRoot } from 'react-dom/client';
import { createBrowserRouter, Navigate } from 'react-router';
import { RouterProvider } from 'react-router/dom';
import './index.css';
import { Layout } from './layout/Layout';
import { Diagnostics } from './screens/Diagnostics';
import { Drive } from './screens/Drive';
import { Map } from './screens/Map';
import { Placeholder } from './screens/Placeholder';
import { Sensors } from './screens/Sensors';

const router = createBrowserRouter([
  {
    element: <Layout />,
    children: [
      {
        path: '/drive',
        element: <Drive />,
      },
      {
        path: '/map',
        element: <Map />,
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
      { path: '/diagnostics/sensors', element: <Sensors /> },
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
