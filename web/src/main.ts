import './style.css';
import { App } from './app';

const app = new App(document.getElementById('app')!);
app.start().catch((error) => console.error(error));
