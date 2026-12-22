import '../../shared/theme.js';
import { createApp } from 'vue';
import App from '../../rnea/src/App.vue';
import '../../rnea/src/style.css';
import * as forward from './tutorial.js';

createApp(App, { app: 'aba', forward }).mount('#app');
