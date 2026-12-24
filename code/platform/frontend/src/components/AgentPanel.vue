<script setup lang="ts">
import { nextTick, ref, watch } from 'vue'
import { useAgentStore } from '@/stores/agent'

const agent = useAgentStore()
const input = ref('')
const imagePreview = ref('') // dataURL（同帧作 image_b64 上送，后端兼容 data: 前缀）
const fileInput = ref<HTMLInputElement | null>(null)
const msgsBox = ref<HTMLElement | null>(null)

const TOOL_LABEL: Record<string, string> = {
  launch_task: '发起任务',
  get_task: '查询任务',
  list_scenes: '列出场景',
  list_policies: '列出策略',
  get_evidence: '查看证据',
  deploy_policy: '下发策略',
}

watch(
  () => agent.messages.length,
  async () => {
    await nextTick()
    msgsBox.value?.scrollTo({ top: msgsBox.value.scrollHeight })
  },
)
watch(
  () => agent.panelOpen,
  async (open) => {
    if (open) await nextTick()
  },
)

async function send() {
  const text = input.value.trim()
  if ((!text && !imagePreview.value) || agent.busy) return
  const img = imagePreview.value
  input.value = ''
  imagePreview.value = ''
  await agent.send(text || '请看这张图', img || undefined, img || undefined)
}

function onPickImage(ev: Event) {
  const file = (ev.target as HTMLInputElement).files?.[0]
  if (!file) return
  const reader = new FileReader()
  reader.onload = () => {
    imagePreview.value = String(reader.result ?? '')
  }
  reader.readAsDataURL(file)
  ;(ev.target as HTMLInputElement).value = ''
}

async function onEnterKey() {
  if (!agent.busy) await send()
}
</script>

<template>
  <div class="agent-panel" :class="{ open: agent.panelOpen }">
    <div class="agent-header">
      <span class="status-dot live"></span>
      <span class="agent-title">AI 智能助手</span>
      <span class="tag ai">GLM 编排</span>
      <span style="flex: 1"></span>
      <button class="btn agent-mini-btn" aria-label="新会话" title="新会话" @click="agent.newSession()">＋</button>
      <button class="btn agent-mini-btn" aria-label="关闭助手面板" @click="agent.togglePanel(false)">×</button>
    </div>

    <div class="agent-session-row">
      <select class="form-input agent-select" aria-label="会话选择" :value="agent.currentId" @change="agent.selectSession(($event.target as HTMLSelectElement).value)">
        <option v-for="s in agent.sessions" :key="s.id" :value="s.id">
          {{ s.title }}（{{ s.message_count }} 条{{ s.pending_confirmations ? ` · ${s.pending_confirmations} 待确认` : '' }}）
        </option>
        <option v-if="!agent.sessions.length" value="">暂无会话</option>
      </select>
    </div>

    <div ref="msgsBox" class="agent-msgs">
      <div v-if="!agent.messages.length" class="agent-empty">
        对话式发起 / 查询任务，例如：<br />
        <span class="agent-example">「现在有哪些场景？」</span>
        <span class="agent-example">「查一下最近的任务状态」</span>
        <span class="agent-example">「用 avoid_case_tower1 航线发起一次 m2b 避障任务」</span>
      </div>
      <div
        v-for="m in agent.messages"
        :key="m.key"
        class="agent-msg"
        :class="m.role === 'user' ? 'user' : m.role === 'assistant' ? (m.isError ? 'ai err' : 'ai') : 'tool-step'"
      >
        <img v-if="m.image" :src="m.image" class="agent-msg-img" alt="用户发送的图片" />
        <span v-if="m.role !== 'user'" class="agent-tag">{{ m.role === 'assistant' ? 'GLM' : TOOL_LABEL[m.toolName ?? ''] ?? m.toolName }}</span>
        <span class="agent-msg-text" :class="{ pre: m.role === 'assistant' }">{{ m.content }}</span>
      </div>

      <!-- 确认卡（下发类工具；票据 08 安全边界） -->
      <div v-for="c in agent.confirmations" :key="c.id" class="agent-confirm" :class="{ resolved: c.status !== 'pending' }">
        <div class="agent-confirm-title">
          人工确认卡 · {{ c.status === 'pending' ? '待确认' : c.status === 'executed' ? '已执行' : '已驳回' }}
        </div>
        <div class="agent-confirm-body">{{ c.summary }}</div>
        <div class="agent-confirm-detail mono">{{ JSON.stringify(c.detail) }}</div>
        <div v-if="c.status === 'pending'" class="agent-confirm-actions">
          <button class="btn btn-primary" :disabled="agent.busy" @click="agent.confirmCard(c, true)">确认下发</button>
          <button class="btn" @click="agent.confirmCard(c, false)">忽略</button>
        </div>
        <div v-else-if="c.result" class="agent-confirm-result mono">{{ JSON.stringify(c.result) }}</div>
      </div>

      <div v-if="agent.busy" class="agent-msg ai"><span class="agent-tag">GLM</span><span class="agent-msg-text">思考中…</span></div>
    </div>

    <div v-if="imagePreview" class="agent-image-preview">
      <img :src="imagePreview" alt="待发送图片预览" />
      <button class="btn agent-mini-btn" aria-label="移除图片" @click="imagePreview = ''">×</button>
    </div>

    <div class="agent-input-row">
      <button class="btn agent-mini-btn" aria-label="发送图片（多模态）" title="发送图片（多模态）" @click="fileInput?.click()">图</button>
      <input ref="fileInput" type="file" accept="image/*" style="display: none" @change="onPickImage" />
      <input
        v-model="input"
        class="form-input"
        :disabled="agent.busy"
        aria-label="助手指令输入"
        placeholder="输入业务指令，如「给机器狗发起一次 PPO 训练」"
        @keydown.enter="onEnterKey"
      />
      <button class="btn btn-primary" :disabled="agent.busy" @click="send">发送</button>
    </div>
    <div class="agent-foot">下发类操作（发起任务/下发策略）需人工确认卡确认后执行</div>
  </div>

  <button class="agent-toggle" :class="{ open: agent.panelOpen }" @click="agent.togglePanel()">
    AI 助手<template v-if="agent.pendingCount()"> · {{ agent.pendingCount() }} 待确认</template>
  </button>
</template>

<style scoped>
/* —— 全局右侧抽屉（原型 .agent-panel 语言：Palantir 风 / 1px 发丝线 / 方角） —— */
.agent-panel {
  position: fixed;
  top: 52px;
  right: 0;
  bottom: 0;
  width: 380px;
  background: var(--bg-elevated);
  border-left: 1px solid var(--border);
  transform: translateX(100%);
  transition: transform 0.22s ease;
  display: flex;
  flex-direction: column;
  z-index: 60;
}
.agent-panel.open {
  transform: translateX(0);
  box-shadow: -12px 0 32px rgba(0, 0, 0, 0.35);
}
.agent-toggle {
  position: fixed;
  right: 0;
  top: 260px;
  writing-mode: vertical-rl;
  padding: 14px 6px;
  background: var(--bg-elevated);
  color: var(--accent);
  border: 1px solid var(--border);
  border-right: none;
  font-size: 12px;
  letter-spacing: 0.12em;
  cursor: pointer;
  z-index: 59;
}
.agent-toggle.open {
  right: 380px;
  writing-mode: horizontal-tb;
  top: 58px;
  padding: 4px 12px;
}
.agent-header {
  display: flex;
  align-items: center;
  gap: 8px;
  padding: 10px 14px;
  border-bottom: 1px solid var(--border);
}
.agent-title {
  font-size: 12px;
  letter-spacing: 0.14em;
}
.agent-mini-btn {
  padding: 1px 8px;
  font-size: 12px;
}
.agent-session-row {
  padding: 8px 14px;
  border-bottom: 1px solid var(--border);
}
.agent-select {
  width: 100%;
  font-size: 12px;
  padding: 4px 8px;
}
.agent-msgs {
  flex: 1;
  overflow-y: auto;
  padding: 14px;
  display: flex;
  flex-direction: column;
  gap: 10px;
}
.agent-empty {
  color: var(--text-secondary);
  font-size: 12px;
  line-height: 2;
}
.agent-example {
  display: block;
  font-family: var(--mono);
  color: var(--accent);
}
.agent-msg {
  max-width: 92%;
  padding: 8px 10px;
  font-size: 14px;
  line-height: 1.6;
  border: 1px solid var(--border);
}
.agent-msg.user {
  align-self: flex-end;
  background: rgba(61, 158, 142, 0.16);
  border-color: var(--accent-dim);
}
.agent-msg.ai {
  align-self: flex-start;
  background: var(--bg-primary);
}
.agent-msg.ai.err {
  border-color: var(--danger-border);
  color: var(--danger);
}
.agent-msg.tool-step {
  align-self: stretch;
  background: var(--bg-primary);
  font-family: var(--mono);
  font-size: 12px;
  color: var(--text-secondary);
  border-style: dashed;
}
.agent-tag {
  display: inline-block;
  font-size: 12px;
  letter-spacing: 0.1em;
  color: var(--accent);
  border: 1px solid var(--accent-dim);
  padding: 0 5px;
  margin-bottom: 4px;
  text-transform: uppercase;
}
.agent-msg-text.pre {
  white-space: pre-wrap;
}
.agent-msg-img {
  max-width: 100%;
  display: block;
  margin-bottom: 6px;
  border: 1px solid var(--border);
}
/* 确认卡（原型 .agent-confirm：warning 边框卡） */
.agent-confirm {
  align-self: stretch;
  border: 1px solid var(--warning);
  background: var(--warning-bg);
  padding: 10px 12px;
  font-size: 14px;
}
.agent-confirm.resolved {
  border-color: var(--border);
  background: transparent;
  opacity: 0.75;
}
.agent-confirm-title {
  font-size: 12px;
  letter-spacing: 0.12em;
  color: var(--warning-text);
  text-transform: uppercase;
  margin-bottom: 6px;
}
.agent-confirm-body {
  margin-bottom: 6px;
}
.agent-confirm-detail {
  font-size: 12px;
  color: var(--text-secondary);
  word-break: break-all;
  margin-bottom: 8px;
}
.agent-confirm-actions {
  display: flex;
  gap: 8px;
}
.agent-confirm-result {
  font-size: 12px;
  color: var(--accent);
  word-break: break-all;
}
.agent-image-preview {
  display: flex;
  align-items: center;
  gap: 8px;
  padding: 8px 14px;
  border-top: 1px solid var(--border);
}
.agent-image-preview img {
  height: 44px;
  border: 1px solid var(--border);
}
.agent-input-row {
  display: flex;
  gap: 8px;
  padding: 10px 14px;
  border-top: 1px solid var(--border);
}
.agent-input-row .form-input {
  flex: 1;
}
.agent-foot {
  padding: 6px 14px 10px;
  font-size: 12px;
  color: var(--text-secondary);
  letter-spacing: 0.06em;
}
</style>
