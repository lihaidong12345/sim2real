/** 键盘事件的目标是否是输入类控件（输入框、文本域、下拉框、可编辑区）。
 *  挂在 window 上的全局按键监听遇到这类目标应直接返回，把按键留给正在打字的控件。 */
export function isInputControl(target: EventTarget | null): boolean {
  if (!(target instanceof HTMLElement)) return false
  const tag = target.tagName
  return tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT' || target.isContentEditable
}
