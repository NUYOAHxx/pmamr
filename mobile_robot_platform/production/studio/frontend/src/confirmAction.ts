// Use a native modal for focus trapping, Escape and restoration of keyboard focus.
export function confirmAction(title: string, text: string, action: string, destructive = false) {
  return new Promise<boolean>((resolve) => {
    const dialog = document.createElement('dialog')
    dialog.className = 'studioConfirm'
    dialog.setAttribute('aria-labelledby', 'studioConfirmTitle')
    dialog.setAttribute('aria-describedby', 'studioConfirmText')
    const heading = document.createElement('h3')
    heading.id = 'studioConfirmTitle'
    heading.textContent = title
    const body = document.createElement('p')
    body.id = 'studioConfirmText'
    body.textContent = text
    const controls = document.createElement('form')
    controls.method = 'dialog'
    const cancel = document.createElement('button')
    cancel.textContent = '取消'
    cancel.value = 'cancel'
    cancel.autofocus = true
    const approve = document.createElement('button')
    approve.className = destructive ? 'confirmDanger' : 'primary'
    approve.value = 'confirm'
    approve.textContent = action
    controls.append(cancel, approve)
    dialog.append(heading, body, controls)
    dialog.addEventListener(
      'close',
      () => {
        dialog.remove()
        resolve(dialog.returnValue === 'confirm')
      },
      { once: true },
    )
    document.body.append(dialog)
    dialog.showModal()
  })
}
