import js from '@eslint/js';
import prettier from 'eslint-config-prettier';
import reactHooks from 'eslint-plugin-react-hooks';
import reactRefresh from 'eslint-plugin-react-refresh';
import globals from 'globals';
import tseslint from 'typescript-eslint';

/** Folder boundaries from docs/ARCHITECTURE.md §2. */
const restrict = (patterns) => ({
  'no-restricted-imports': ['error', { patterns }],
});

const deepCore = {
  group: ['**/core/*', '**/core/**', '!**/core/index', '!**/core/index.ts'],
  message: 'Import kinematics through the @core barrel only.',
};

export default tseslint.config(
  { ignores: ['dist', 'coverage', 'node_modules', 'public'] },
  {
    files: ['**/*.{ts,tsx}'],
    extends: [js.configs.recommended, ...tseslint.configs.recommended],
    languageOptions: {
      ecmaVersion: 2022,
      globals: { ...globals.browser },
    },
    plugins: {
      'react-hooks': reactHooks,
      'react-refresh': reactRefresh,
    },
    rules: {
      'react-hooks/rules-of-hooks': 'error',
      'react-hooks/exhaustive-deps': 'warn',
      'react-refresh/only-export-components': ['warn', { allowConstantExport: true }],
      '@typescript-eslint/no-unused-vars': [
        'error',
        { argsIgnorePattern: '^_', varsIgnorePattern: '^_' },
      ],
      '@typescript-eslint/consistent-type-imports': 'error',
    },
  },
  {
    files: ['src/core/**/*.ts'],
    rules: restrict([
      {
        group: [
          'react',
          'react-dom',
          'three',
          '@react-three/*',
          'zustand',
          'roslib',
          'urdf-loader',
        ],
        message: 'src/core must stay framework-free.',
      },
      {
        group: ['@state', '**/state/**', '**/scene/**', '**/ui/**', '**/io/**'],
        message: 'core may not depend on app layers.',
      },
    ]),
  },
  {
    files: ['src/state/**/*.ts'],
    rules: restrict([
      deepCore,
      { group: ['**/scene/**', '**/ui/**', '**/io/**'], message: 'state may only depend on core.' },
    ]),
  },
  {
    files: ['src/scene/**/*.{ts,tsx}'],
    rules: restrict([
      deepCore,
      { group: ['**/ui/**', '**/io/**'], message: 'scene may only depend on core and state.' },
    ]),
  },
  {
    files: ['src/ui/**/*.{ts,tsx}'],
    rules: restrict([deepCore, { group: ['**/scene/**'], message: 'ui may not depend on scene.' }]),
  },
  {
    files: ['src/io/**/*.{ts,tsx}'],
    rules: restrict([
      deepCore,
      { group: ['**/scene/**', '**/ui/**'], message: 'io may only depend on core and state.' },
    ]),
  },
  {
    files: ['**/*.test.ts', 'tests/**/*.ts'],
    rules: { 'no-restricted-imports': 'off' },
  },
  {
    files: ['vite.config.ts', 'eslint.config.js'],
    languageOptions: { globals: { ...globals.node } },
  },
  prettier,
);
