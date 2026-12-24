import { defineStore } from 'pinia'
import {
  api,
  type AgentConfirmDTO,
  type AgentMessageDTO,
  type AgentSessionDTO,
} from '@/api/client'
import { useUiStore } from '@/stores/ui'

/** Agent 面板消息渲染模型：assistant 工具调用与其 tool 结果合并为一条「工具步骤」 */
export interface AgentMsgView {
  key: string
  role: 'user' | 'assistant' | 'tool'
  content: string
  image?: string // 用户发的图（本地 dataURL 预览，不入库）
  toolName?: string
  toolOk?: boolean
  isError?: boolean
}

function brief(s: string, max = 160): string {
  return s.length > max ? s.slice(0, max) + '…' : s
}

function viewFromMessages(messages: AgentMessageDTO[]): AgentMsgView[] {
  // 先收集 tool 结果（tool_call_id → 摘要/成败）
  const results = new Map<string, { brief: string; ok: boolean }>()
  for (const m of messages) {
    if (m.role !== 'tool') continue
    let ok = true
    let text = String(m.content ?? '')
    try {
      const parsed = JSON.parse(text)
      ok = !parsed.error
      text = parsed.error ? String(parsed.error) : JSON.stringify(parsed)
    } catch {
      /* 原样 */
    }
    results.set(m.tool_call_id ?? '', { brief: brief(text), ok })
  }
  const out: AgentMsgView[] = []
  let i = 0
  for (const m of messages) {
    if (m.role === 'user') {
      const text = typeof m.content === 'string' ? m.content : ''
      out.push({ key: `m${i++}`, role: 'user', content: text })
    } else if (m.role === 'assistant' && m.tool_calls?.length) {
      for (const tc of m.tool_calls) {
        const r = results.get(tc.id)
        out.push({
          key: `m${i++}`,
          role: 'tool',
          content: r ? r.brief : brief(tc.function.arguments),
          toolName: tc.function.name,
          toolOk: r?.ok,
          isError: r ? !r.ok : undefined,
        })
      }
    } else if (m.role === 'assistant' && typeof m.content === 'string' && m.content.trim()) {
      out.push({ key: `m${i++}`, role: 'assistant', content: m.content })
    }
  }
  return out
}

export const useAgentStore = defineStore('agent', {
  state: () => ({
    panelOpen: false,
    busy: false,
    sessions: [] as AgentSessionDTO[],
    currentId: '' as string,
    messages: [] as AgentMsgView[],
    confirmations: [] as AgentConfirmDTO[],
    dailyReport: '' as string,
    dailyReportAt: '' as string,
    reportBusy: false,
  }),
  actions: {
    togglePanel(open?: boolean) {
      this.panelOpen = open ?? !this.panelOpen
      if (this.panelOpen) void this.loadSessions()
    },
    async loadSessions() {
      try {
        this.sessions = await api.listAgentSessions()
        if (!this.currentId && this.sessions.length) {
          await this.selectSession(this.sessions[0].id)
        }
      } catch {
        /* 后端离线：面板仍可开，发送时报错 */
      }
    },
    async newSession(): Promise<string> {
      const s = await api.createAgentSession()
      this.sessions.unshift(s)
      await this.selectSession(s.id)
      return s.id
    },
    async selectSession(id: string) {
      this.currentId = id
      const detail = await api.getAgentSession(id)
      this.messages = viewFromMessages(detail.messages)
      this.confirmations = Object.values(detail.confirmations).sort((a, b) =>
        a.created_at < b.created_at ? 1 : -1,
      )
    },
    /** 发送（工作台 NL 框与面板共用）：无会话则先建 */
    async send(text: string, imageB64?: string, imagePreview?: string) {
      const ui = useUiStore()
      if (!text.trim() && !imageB64) return
      if (!this.currentId) await this.newSession()
      this.busy = true
      this.messages.push({
        key: `local-${Date.now()}`,
        role: 'user',
        content: text,
        image: imagePreview,
      })
      try {
        const turn = await api.sendAgentMessage(this.currentId, text, imageB64)
        // 本地把本轮工具轨迹并入（免重拉 detail）
        for (const t of turn.trace) {
          this.messages.push({
            key: `trace-${t.tool}-${this.messages.length}`,
            role: 'tool',
            content: JSON.stringify(t.args),
            toolName: t.tool,
            toolOk: t.ok,
            isError: !t.ok,
          })
        }
        if (turn.reply) {
          this.messages.push({ key: `reply-${Date.now()}`, role: 'assistant', content: turn.reply })
        }
        if (turn.confirmations.length) {
          this.confirmations.unshift(...turn.confirmations)
        }
        void this.loadSessions()
      } catch (e) {
        this.messages.push({
          key: `err-${Date.now()}`,
          role: 'assistant',
          content: `调用失败：${(e as Error).message}`,
          isError: true,
        })
        ui.push('err', 'Agent 调用失败')
      } finally {
        this.busy = false
      }
    },
    async confirmCard(card: AgentConfirmDTO, approved: boolean) {
      const ui = useUiStore()
      try {
        const resolved = await api.confirmAgent(this.currentId, card.id, approved)
        const idx = this.confirmations.findIndex((c) => c.id === card.id)
        if (idx >= 0) this.confirmations.splice(idx, 1, resolved)
        this.messages.push({
          key: `confirm-${card.id}`,
          role: 'tool',
          content: approved
            ? `已确认执行：${card.summary} → ${JSON.stringify(resolved.result ?? {})}`
            : `已驳回：${card.summary}`,
          toolName: card.tool,
          toolOk: approved,
          isError: false,
        })
        ui.push('ok', approved ? '确认卡已执行' : '确认卡已驳回')
      } catch (e) {
        ui.push('err', `确认失败：${(e as Error).message}`)
      }
    },
    async generateReport() {
      const ui = useUiStore()
      this.reportBusy = true
      try {
        const r = await api.dailyReport()
        this.dailyReport = r.report
        this.dailyReportAt = r.generated_at
      } catch (e) {
        ui.push('err', `日报生成失败：${(e as Error).message}`)
      } finally {
        this.reportBusy = false
      }
    },
    pendingCount(): number {
      return this.confirmations.filter((c) => c.status === 'pending').length
    },
  },
})
