// Offline, built-in Node test runner. No browser server or GPU.
const {test} = require('node:test')
const assert = require('node:assert/strict')
const fs = require('node:fs')
const path = require('node:path')
const vm = require('node:vm')
const makeDemo = require('../preview.js')

test('five actions put the block in the hole, without a network service', () => {
  const demo = makeDemo()
  for (const action of ['move 0 0 -110','close','move 0 0 150','move 0 -120 0','open']) {
    assert.equal(demo.hint(), action)
    demo.execute(action)
  }
  assert.match(demo.hint(), /演示完成/)
  assert.equal(demo.state().commands, 5)
  for (const image of Object.values(demo.state().images)) {
    assert.match(image, /^data:image\/svg\+xml/)
    assert.match(decodeURIComponent(image), /已放入/)
  }
})

test('bad commands leave the state unchanged', () => {
  const demo = makeDemo()
  const before = demo.state()
  for (const action of ['wait 0','wait 61','move 150 1 0','goto NaN 0 0','open 1','end']) {
    assert.throws(()=>demo.execute(action))
  }
  assert.deepEqual(demo.state(), before)
  demo.execute('close')
  assert.equal(demo.hint(),'open')
})

test('HTML file entry, manual submission, suggestion and reset stay offline', () => {
  const read = name => fs.readFileSync(path.join(__dirname,'..',name),'utf8')
  const html = read('index.html')
  const node = () => ({dataset:{},style:{},classList:{add(){},toggle(){},contains(){return false}},
                        after(child){this.next = child},focus(){}})
  const byId = Object.fromEntries([...html.matchAll(/ id="([^"]+)"/g)].map(m=>[m[1],node()]))
  const actions = [...html.matchAll(/ data-c="([^"]+)"/g)].map(m=>({...node(),dataset:{c:m[1]}}))
  let script, calls = 0
  const page = {
    body:node(),head:{appendChild(tag){script=tag.src}},createElement:node,
    getElementById:id=>byId[id],querySelector:node,
    querySelectorAll:q=>q==='[data-c]'?actions:[]
  }
  const ctx = vm.createContext({document:page,location:{protocol:'file:',hash:''},history:{},
    setInterval(fn){fn()},setTimeout(){},performance:{now:()=>1},fetch(){calls++;throw Error('network')}})
  vm.runInContext(html.match(/<script>([\s\S]*?)<\/script>/)[1],ctx)
  assert.equal(script,'./preview.js')
  vm.runInContext(read('preview.js'),ctx)
  assert.equal(byId.phase.textContent,'离线')
  assert.equal(byId.go.disabled,false)
  byId.cmd.value='move 0 0 -110'
  byId.send.onsubmit({preventDefault(){}})
  actions.find(a=>a.dataset.c==='close').onclick()
  for(let i=0;i<3;i++) byId.pixel.next.onclick()
  assert.match(byId.pixel.textContent,/演示完成/)
  byId.retry.onclick()
  assert.match(byId.pixel.textContent,/move 0 0 -110/)
  assert.equal(calls,0)
})
