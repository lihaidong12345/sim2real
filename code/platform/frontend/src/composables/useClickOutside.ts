import { onMounted, onUnmounted, type Ref } from 'vue'

/** 票 106 P2-4：顶栏下拉/浮层的通用「点击外部关闭」（铃铛/用户菜单/项目选择器/搜索共用）。 */
export function useClickOutside(el: Ref<HTMLElement | null>, onClose: () => void) {
  function onDocMousedown(e: MouseEvent) {
    const target = e.target as Node
    if (el.value && !el.value.contains(target)) onClose()
  }
  onMounted(() => document.addEventListener('mousedown', onDocMousedown))
  onUnmounted(() => document.removeEventListener('mousedown', onDocMousedown))
}
