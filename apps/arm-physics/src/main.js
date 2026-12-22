import '../../shared/theme.js';
import { createApp } from 'vue';
import App from '../../rnea/src/App.vue';
import '../../rnea/src/style.css';

createApp(App, { app: 'arm-physics' }).mount('#app');
