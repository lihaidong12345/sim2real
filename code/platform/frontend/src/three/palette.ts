/**
 * 3D/画布配色单一出口（票104）。
 * 语义色一律读 main.css 令牌（唯一色值来源）；仅场景美术色（光照/天空/中性几何体）
 * 以常量留在此处——它们描述物理场景观感，不参与 UI 主题切换。
 */
import { cssVar } from '@/lib/theme'

/** 设计令牌（UI 语义色） */
export const TOKEN = {
  accent: cssVar('--accent-text', '#4dbfaa'),
  accentDim: cssVar('--accent-dim', '#2a7a6d'),
  warning: cssVar('--warning-text', '#d9b03f'),
  alert: cssVar('--status-error', '#e05a4a'),
  ok: cssVar('--status-ok', '#46d97a'),
  info: cssVar('--info', '#6fa8ff'),
  textPrimary: cssVar('--text-primary', '#d0d4da'),
  textInverse: cssVar('--text-inverse', '#111214'),
  textOnAccent: cssVar('--text-on-accent', '#fff'),
  border: cssVar('--border', '#2a2d33'),
  borderSubtle: cssVar('--border-subtle', '#1f2126'),
  bgRoot: cssVar('--bg-root', '#111214'),
  bgCanvas: cssVar('--bg-canvas', '#101418'),
  bgDiagram: cssVar('--bg-diagram', '#16171a'),
}

/** 场景美术色（近黑/中性灰/光照，非 UI 令牌） */
export const SCENE = {
  ground: '#1b1e22',
  tower: '#3d4450',
  part: '#3d4450',
  wire: '#d1d5db',
  wall: '#33363b',
  meshNeutral: '#787d84',
  replicaBg: '#83878d',
  horizon: '#e9ebe8',
  lightWhite: '#ffffff',
  lightCool: '#e8f0f4',
  lightSky: '#9fb4c4',
  lightGround: '#1c1e22',
  sunWarm: '#fff4e0',
  sunReplica: '#fff2dc',
  trail: '#7fd8c8',
  contactOff: '#5a6068',
  gridMajor: '#8a8f96',
  gridMinor: '#82878e',
  gridMajorDark: '#39424c',
  gridMinorDark: '#1c2126',
}
