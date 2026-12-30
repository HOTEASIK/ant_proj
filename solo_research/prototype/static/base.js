const $=s=>document.querySelector(s), KEY=location.pathname
const el=(t,p={},...c)=>{const e=Object.assign(document.createElement(t),p);e.append(...c);return e}
const WHY={LOGIN:'로그인이 끝났습니다. 다시 로그인하세요.',BAD_LOGIN:'번호나 비밀번호가 맞지 않습니다.',NOT_ALLOWED:'이 계정으로는 할 수 없습니다.',NOT_OWNER:'호출한 사람만 할 수 있습니다.',NOT_FOUND:'임무를 찾을 수 없습니다.',ALREADY_FINISHED:'이미 끝난 임무입니다.',WRONG_PHASE:'지금 단계에서는 할 수 없습니다.',OVERWEIGHT:'5 kg을 넘습니다. 개수를 줄이세요.',WRONG_ITEM:'제품을 다시 고르세요.',CONSENT:'위치정보 이용에 먼저 동의해야 합니다.',COMM_LOST:'로봇과 연결이 끊겨 있습니다.',ROS_DOWN:'로봇 프로그램이 꺼져 있어 전달하지 못했습니다. 관제에 알리세요.',NO_ANSWER:'로봇이 답하지 않아 처리됐는지 알 수 없습니다. 아래 상태를 확인하세요.',NET:'서버에 연결할 수 없습니다. 전달되지 않았을 수 있습니다.'}
let token=sessionStorage.getItem(KEY)
async function api(method,url,body){
  let r;try{r=await fetch(url,{method,headers:{'Content-Type':'application/json',Authorization:'Bearer '+token},body:body&&JSON.stringify(body)})}catch{throw new Error('NET')}
  const j=await r.json().catch(()=>({}));if(!r.ok){if(r.status==401&&j.detail=='LOGIN')logout();throw new Error(typeof j.detail=='string'?j.detail:'WRONG_ITEM')}return j}
const say=(m,info)=>{const n=$('#note');n.textContent=m||'';n.hidden=!m;n.classList.toggle('info',!!info)}
async function act(b,f,done){b.disabled=true;say();try{await f();done&&say(done,true)}catch(e){say(WHY[e.message]||'처리하지 못했습니다: '+e.message)}finally{b.disabled=false}}
function logout(){sessionStorage.removeItem(KEY);token=null;location.reload()}
let lastMsg=0
function live(on){ // 연결이 끊기면 스스로 다시 연결한다
  const w=new WebSocket((location.protocol=='https:'?'wss://':'ws://')+location.host+'/ws/state')
  w.onopen=()=>w.send(token);w.onmessage=e=>{lastMsg=Date.now();on(JSON.parse(e.data))}
  w.onclose=e=>e.code==4401?logout():setTimeout(()=>live(on),1000)}
function loginForm(role,ready){
  if(token){$('#login').hidden=true;return ready()}
  $('#login').onsubmit=async e=>{e.preventDefault();act($('#login button'),async()=>{
    const r=await api('POST','/api/login',{account_id:$('#acc').value.trim(),password:$('#pw').value});if(r.role!=role)throw new Error('NOT_ALLOWED')
    token=r.token;sessionStorage.setItem(KEY,token);sessionStorage.setItem('consent'+KEY,r.consent?1:'');$('#login').hidden=true;ready()})}}
const dur=s=>s<0?'':s<60?`${Math.ceil(s)}초`:`${Math.floor(s/60)}분 ${Math.round(s%60)}초`
