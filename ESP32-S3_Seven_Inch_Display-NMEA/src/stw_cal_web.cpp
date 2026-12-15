// stw_cal_web.cpp — the water speed calibration's web page (/stw-cal)
// (see stw_calibration.h)

#include "stw_calibration.h"
#include "network_setup.h"     // web_page_style
#include "unit_convert.h"
#include <WebServer.h>

static String js_text(const char* s) {
    String o;
    for (; *s; s++) {
        if (*s == '"' || *s == '\\') o += '\\';
        o += (uint8_t)*s < 0x20 ? ' ' : *s;
    }
    return o;
}

static void add_num(String& j, const char* key, float v, int decimals) {
    j += ",\""; j += key; j += "\":";
    if (isfinite(v)) j += String(v, (unsigned)decimals); else j += "null";
}

static void add_curve(String& j, const char* key, const StwCurve& c) {
    j += ",\""; j += key; j += "\":[";
    for (int i = 0; i < c.n; i++) {
        if (i) j += ',';
        j += '['; j += String(c.p[i].raw, 4); j += ','; j += String(c.p[i].real, 4); j += ']';
    }
    j += ']';
}

// Speeds in m/s; the page multiplies by k for the unit the displays use
static String status_json() {
    const StwCurve c = stw_cal_saved();
    const StwLive live = stw_cal_live();
    StwRunView v;
    stw_run_view(&v);
    String j;
    j.reserve(2500);
    j = "{\"u\":\""; j += speed_unit_label();
    j += "\",\"k\":"; j += String(convert_speed(1.0f), 5);
    j += ",\"rev\":"; j += String(stw_cal_revision());
    j += ",\"on\":"; j += c.on ? '1' : '0';
    add_curve(j, "pts", c);
    add_num(j, "raw", live.raw, 3);
    add_num(j, "sog", live.sog, 3);
    add_num(j, "cog", live.cog, 0);
    add_num(j, "hdg", live.hdg, 0);
    j += ",\"state\":"; j += String((int)v.state);
    if (v.state != STW_RUN_IDLE) {
        j += ",\"title\":\""; j += js_text(v.title);
        j += "\",\"text\":\""; j += js_text(v.text);
        j += "\",\"hint\":\""; j += js_text(v.hint);
        j += "\",\"q\":\""; j += v.quality;
        j += "\",\"hold\":"; j += String(v.hold_pct);
        j += ",\"next\":"; j += v.can_next ? '1' : '0';
        j += ",\"matched\":"; j += String(v.matched);
        // Each speed: sensor and GPS on the way out, then on the way back if it's been done
        j += ",\"legs\":[";
        for (int i = 0; i < v.n; i++) {
            char b[80];
            const StwLegPoint &o = v.out[i], &k = v.back[i];
            snprintf(b, sizeof(b), "%s[%.3f,%.3f", i ? "," : "", o.raw, hypotf(o.vn, o.ve));
            j += b;
            if (v.have[i]) { snprintf(b, sizeof(b), ",%.3f,%.3f", k.raw, hypotf(k.vn, k.ve)); j += b; }
            j += ']';
        }
        j += ']';
        add_curve(j, "result", v.result);
    }
    j += '}';
    return j;
}

static const char PAGE[] PROGMEM = R"html(
<title>Water Speed Calibration</title><style>
.steps{display:flex;gap:8px;margin:10px 0}.steps div{flex:1;padding:6px;border-radius:6px;background:#eef1f7;color:#888;text-align:center;font-size:.9em}
.steps div.on{background:#1565c0;color:#fff}.steps div.done{background:#c8e6c9;color:#2e7d32}
.bar{height:18px;background:#e6e9f2;border-radius:9px;overflow:hidden}.bar div{height:100%;background:#43a047;width:0}
#hint{color:#c62828;font-weight:bold;min-height:1.2em}
canvas{background:#fff;border:1px solid #dde;touch-action:none;max-width:100%}
.cols{display:flex;gap:16px;flex-wrap:wrap;justify-content:center;align-items:flex-start}
#tab td,#tab th{padding:3px 6px;text-align:center}#tab input{width:80px}#tab tr.sel td{background:#e3f0ff}
.live{background:#f1f7ff;border:1px solid #dbe8ff;border-radius:6px;padding:8px;text-align:center;margin:8px 0}
.note{color:#666;font-size:.9em}.c{text-align:center}#msg{min-height:1.2em;font-weight:bold}
</style></head><body><div class='container'>
<h2>Water Speed Calibration</h2>
<p class='note'>Corrects the speed through water from NMEA 0183 (VHW and VBW sentences) everywhere on the display.
Water speed from NMEA 2000, and the log distance your instrument sends, aren't changed.</p>
<div class='live' id='live'>connecting...</div>
<div id='run' style='display:none'>
 <div class='steps'><div id='s1'><b>1. One direction</b><br><span id='n1'></span></div><div id='s2'><b>2. Opposite direction</b><br><span id='n2'></span></div><div id='s3'><b>3. Check &amp; save</b><br><span id='n3'></span></div></div>
 <h3 id='title' style='margin:6px 0'></h3><p id='text'></p><p id='hint'></p>
 <div id='hold'><div class='bar'><div id='bar'></div></div><p class='c' id='prog' style='margin:4px 0 10px'></p></div>
</div>
<div class='cols'><div><canvas id='g' width='460' height='420'></canvas><p class='note c' id='key' style='margin:4px 0'></p></div>
<div id='edit'>
 <table id='tab'></table>
 <p><button class='tab-btn' type='button' onclick='addRow()'>Add point</button></p>
 <p><label><input type='checkbox' id='on' onchange='dirty=true;draw()'> Use this calibration</label></p>
 <p><button class='tab-btn' onclick='save()'><b>Save</b></button> <button class='tab-btn' onclick='revert()'>Undo changes</button>
 <button class='tab-btn' onclick='clearAll()'>Clear</button></p><p id='msg'></p>
</div></div>
<div class='c' id='runb' style='display:none;margin:14px 0'>
 <button class='tab-btn' id='bNext' onclick="cmd('next')"></button>
 <button class='tab-btn' id='bSave' onclick="cmd('save')"><b>Save</b></button>
 <button class='tab-btn' onclick="lose('retry')">Start again</button>
 <button class='tab-btn' onclick="lose('cancel')">Cancel</button></div>
<div id='auto'><h3 style='margin-top:20px;border-top:1px solid #e6e9f2;padding-top:12px'>Automatic calibration</h3>
<p>Run the boat one way at a few different speeds, then the opposite way at the same speeds. The display compares the sensor with
the GPS and works out the curve. Comparing the two directions cancels out the current. Allow about 10 minutes in open water,
near slack water if you can. You need a GPS position fix. The steps also show on the display.</p>
<p class='c'><button class='tab-btn' onclick='start()'><b>Start automatic calibration</b></button></p></div>
<p class='c' style='margin-top:14px'><a href='/data'>Back to Data Setup</a></p>
<script>
var $=function(i){return document.getElementById(i)},d=null,P=[],sel=-1,dirty=false,rev=-1,drag=false,ax=6,MAX=10;
var cv=$('g'),g=cv.getContext('2d'),L=44,R=12,T=12,B=34,W=cv.width,H=cv.height;
function r1(v){return Math.round(v*10)/10}
function f1(v){return v==null?'--':(v*d.k).toFixed(1)}
function cmd(c){fetch('/stw-cal/cmd?c='+c,{method:'POST'}).then(poll)}
function lose(c){if(!d.legs.length||d.state>3||confirm('This throws away the speeds recorded so far. Sure?'))cmd(c)}
function start(){if(!dirty||confirm('Your changes to the table haven\'t been saved. Start anyway?'))cmd('start')}
function load(){P=d.pts.map(function(p){return[+(p[0]*d.k).toFixed(2),+(p[1]*d.k).toFixed(2)]});$('on').checked=P.length?!!d.on:true;dirty=false;sel=-1;rev=d.rev;table();draw()}
function revert(){load();msg('')}
function msg(t,ok){$('msg').textContent=t;$('msg').style.color=ok?'#2e7d32':'#c62828'}
function sorted(){return P.slice().sort(function(a,b){return a[0]-b[0]})}
function ev(c,x){if(!c.length||!(x>0))return x;if(x<=c[0][0])return x*c[0][1]/c[0][0];
 for(var i=1;i<c.length;i++)if(x<=c[i][0]){var a=c[i-1],b=c[i];return a[1]+(b[1]-a[1])*(x-a[0])/(b[0]-a[0])}
 var z=c[c.length-1];return x*z[1]/z[0]}
function table(){var h='<tr><th>Sensor<br><small>'+d.u+'</small></th><th>Actual<br><small>'+d.u+'</small></th><th></th><th></th></tr>';
 P.forEach(function(p,i){h+="<tr"+(i==sel?" class='sel'":"")+"><td><input type='number' step='0.1' min='0' value='"+p[0]+"' onchange='ed("+i+",0,this.value)'></td><td><input type='number' step='0.1' min='0' value='"+p[1]+"' onchange='ed("+i+",1,this.value)'></td><td class='note'>"+(p[0]>0?((p[1]/p[0]-1)*100).toFixed(0)+'%':'')+"</td><td><button type='button' class='tab-btn' onclick='del("+i+")'>&times;</button></td></tr>"});
 if(!P.length)h+="<tr><td colspan='4' class='note'>No points yet: click on the graph,<br>or press Add point.</td></tr>";$('tab').innerHTML=h}
function ed(i,a,v){P[i][a]=parseFloat(v)||0;var p=P[i];P=sorted();sel=P.indexOf(p);ch()}
function del(i){P.splice(i,1);sel=-1;ch()}
function ch(){dirty=true;msg('Not saved yet');table();draw()}
function add(x,y){if(P.length>=MAX){msg('10 points is the most.');return false}var p=[r1(x),r1(y)];P.push(p);P=sorted();sel=P.indexOf(p);ch();return true}
function addRow(){var x=d.raw!=null&&d.raw*d.k>=.5?r1(d.raw*d.k):P.length?P[P.length-1][0]+1:5;add(x,ev(sorted(),x))}
function clearAll(){if(confirm('Remove all the points? Nothing changes on the display until you press Save.')){P=[];sel=-1;ch()}}
function save(){var b=new URLSearchParams();b.set('on',$('on').checked?1:0);b.set('p',sorted().map(function(p){return(p[0]/d.k).toFixed(4)+':'+(p[1]/d.k).toFixed(4)}).join(','));
 fetch('/stw-cal/save',{method:'POST',body:b}).then(function(r){return r.json()}).then(function(j){if(j.ok){dirty=false;msg('Saved',true);rev=-2;poll()}else msg(j.msg)}).catch(function(){msg('Not saved: no answer from the display.')})}
function X(v){return L+v*(W-L-R)/ax}function Y(v){return H-B-v*(H-T-B)/ax}
function ln(a,b,c,e,col,w,ds){g.strokeStyle=col;g.lineWidth=w||1;g.setLineDash(ds||[]);g.beginPath();g.moveTo(X(a),Y(b));g.lineTo(X(c),Y(e));g.stroke();g.setLineDash([])}
function dt(x,y,r,c,o){g.beginPath();g.arc(X(x),Y(y),r,0,7);if(o){g.strokeStyle=c;g.lineWidth=3;g.stroke()}else{g.fillStyle=c;g.fill()}}
function cu(c,col,w,ds){if(!c.length)return;var x=0,y=0;c.forEach(function(p){ln(x,y,p[0],p[1],col,w,ds);x=p[0];y=p[1]});var k=y/x,e=Math.min(ax,ax/k);if(e>x)ln(x,y,e,e*k,col,w,ds)}
function sc(c){return c.map(function(p){return p.map(function(v){return v*d.k})})}
function draw(){if(!d)return;var run=d.state>0,legs=run?sc(d.legs):[],res=run?sc(d.result):[],m=3*d.k,i;
 if(!drag){(run?legs.concat(res):P).forEach(function(p){p.forEach(function(v){m=Math.max(m,v)})});[d.raw,d.sog].forEach(function(v){if(v!=null)m=Math.max(m,v*d.k)});
 m*=1.1;var s=m<=8?1:m<=20?2:m<=50?5:10;m=Math.ceil(m/s)*s;if(m>ax||m<ax*.7)ax=m}
 s=ax<=8?1:ax<=20?2:ax<=50?5:10;g.clearRect(0,0,W,H);g.font='12px sans-serif';
 for(i=0;i<=ax+.01;i+=s){ln(i,0,i,ax,'#e6e9f2');ln(0,i,ax,i,'#e6e9f2');g.fillStyle='#666';g.textAlign='center';g.fillText(i,X(i),H-B+16);g.textAlign='right';if(i)g.fillText(i,L-6,Y(i)+4)}
 ln(0,0,ax,ax,'#bbb',1,[4,4]);g.textAlign='left';g.fillStyle='#345';g.fillText((run&&d.state<3?'GPS speed, ':'Actual speed, ')+d.u,L+8,T+12);g.textAlign='right';g.fillText('Sensor speed, '+d.u,W-R-4,H-B-8);
 if(!run){var c=sorted();cu(c,$('on').checked?'#2e7d32':'#aaa',3);if(d.raw!=null){var x=d.raw*d.k;ln(x,0,x,ax,'#ef8a00',1,[5,5]);dt(x,ev(c,x),5,'#ef8a00')}
  P.forEach(function(p,i){dt(p[0],p[1],7,'#2e7d32');if(i==sel)dt(p[0],p[1],12,'#1565c0',1)});$('key').textContent='Click to add a point, drag to move it. Dotted line: no correction. Orange: now.';return}
 if(d.state==3){cu(sc(d.pts),'#aaa',2,[6,4]);cu(res,'#2e7d32',3);res.forEach(function(p){dt(p[0],p[1],7,'#2e7d32')})}
 legs.forEach(function(p){if(d.state==2&&p.length<4)ln(p[0],0,p[0],ax,'#e65100',2,[8,6]);dt(p[0],p[1],5,'#1565c0');if(p.length>3)dt(p[2],p[3],5,'#e65100')});
 if(d.state<3&&d.raw!=null&&d.sog!=null)dt(d.raw*d.k,d.sog*d.k,9,'#ef8a00',1);
 $('key').textContent=d.state==3?'Green: new curve. Grey dashes: the saved one. Blue and orange: GPS speed each way.':'Blue: first direction. Orange: opposite direction (dashed lines: speeds still to do). Ring: now.'}
function pos(e){var r=cv.getBoundingClientRect(),x=(e.clientX-r.left)*W/r.width,y=(e.clientY-r.top)*H/r.height;return{x:x,y:y,a:(x-L)*ax/(W-L-R),b:(H-B-y)*ax/(H-T-B)}}
cv.onpointerdown=function(e){if(!d||d.state>0)return;var p=pos(e),bd=18*18;sel=-1;P.forEach(function(q,i){var t=Math.pow(X(q[0])-p.x,2)+Math.pow(Y(q[1])-p.y,2);if(t<bd){bd=t;sel=i}});
 if(sel<0){if(p.a<=0||p.b<=0||!add(p.a,p.b))return}drag={x:p.x,y:p.y};cv.setPointerCapture(e.pointerId);table();draw()};
cv.onpointermove=function(e){if(!drag||sel<0)return;var p=pos(e);if(drag.x!=null&&Math.abs(p.x-drag.x)<4&&Math.abs(p.y-drag.y)<4)return;drag.x=null;
 [p.a,p.b].forEach(function(v,a){var lo=sel?P[sel-1][a]+.1:.2,hi=sel<P.length-1?P[sel+1][a]-.1:99;P[sel][a]=r1(Math.max(lo,Math.min(hi,v)))});ch()};
cv.onpointerup=cv.onpointercancel=function(){drag=false;draw()};
var busy=false;
function poll(){if(busy)return;busy=true;fetch('/stw-cal/status').then(function(r){return r.json()}).then(function(j){var was=d;d=j;
 if(rev==-1||(d.rev!=rev&&(!dirty||(was&&was.state==3&&d.state==0))))load();else if(d.rev!=rev)msg('The table was changed somewhere else. Save to replace it, or Undo changes to load it.');
 var run=d.state>0,v=$('on').checked&&!run?ev(sorted(),d.raw==null?NaN:d.raw*d.k):NaN;
 $('live').innerHTML='Sensor <b>'+f1(d.raw)+'</b> '+d.u+(isNaN(v)?'':' &rarr; corrected <b>'+v.toFixed(1)+'</b> '+d.u)+' &nbsp; GPS <b>'+f1(d.sog)+'</b> '+d.u+(d.cog==null?'':' '+('00'+d.cog).slice(-3)+'&deg;')+(d.hdg==null?'':' &nbsp; Heading <b>'+('00'+d.hdg%360).slice(-3)+'&deg;</b>');
 $('run').style.display=$('runb').style.display=run?'':'none';$('edit').style.display=$('auto').style.display=run?'none':'';
 if(run){$('title').textContent=d.title;$('text').textContent=d.text;$('hint').textContent=d.hint;$('hold').style.display=d.state<3?'':'none';$('bar').style.width=d.hold+'%';$('prog').textContent='Steady: '+d.hold+'%';
  $('s1').className=d.state==1?'on':'done';$('s2').className=d.state==2?'on':d.state>2?'done':'';$('s3').className=d.state>2?'on':'';
  $('n1').textContent=d.legs.length+' recorded';$('n2').textContent=d.state>1?d.matched+' of '+d.legs.length+' recorded':'';$('n3').textContent=d.state==3?'Fit: '+d.q:'';
  $('bNext').style.display=d.next?'':'none';$('bNext').textContent=d.state==1?'Turn round':'Finish with these';$('bSave').style.display=d.state==3?'':'none'}
 draw()}).catch(function(){$('live').textContent='No answer from the display'}).finally(function(){busy=false})}
poll();setInterval(poll,1000);
</script></div></body></html>)html";

static void handle_page(WebServer& server) {
    String html;
    html.reserve(strlen(web_page_style()) + sizeof(PAGE) + 200);
    html = "<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width, initial-scale=1'>";
    html += web_page_style();
    html += FPSTR(PAGE);
    server.send(200, "text/html", html);
}

// on=0|1, p=raw:actual,raw:actual,... in m/s
static void handle_save(WebServer& server) {
    StwCurve c = {};
    c.on = server.arg("on") == "1";
    const String p = server.arg("p");
    const char* why = nullptr;
    for (const char* s = p.c_str(); *s && !why; ) {
        char *colon, *end;
        const float raw = strtof(s, &colon);
        const float real = *colon == ':' ? strtof(colon + 1, &end) : NAN;
        if (colon == s || *colon != ':' || end == colon + 1 || (*end && *end != ',')) why = "The points couldn't be read.";
        else if (c.n >= STW_CAL_MAX_POINTS) why = "There can be at most 10 points.";
        else {
            c.p[c.n++] = {raw, real};
            s = *end ? end + 1 : end;
        }
    }
    stw_curve_sort(c.p, c.n);
    if (!why) why = stw_cal_save_curve(c);
    String j = why ? "{\"ok\":false,\"msg\":\"" + js_text(why) + "\"}" : String("{\"ok\":true}");
    server.send(200, "application/json", j);
}

void stw_cal_register_routes(WebServer& server) {
    server.on("/stw-cal", HTTP_GET, [&server]() { handle_page(server); });
    server.on("/stw-cal/status", HTTP_GET, [&server]() {
        server.sendHeader("Cache-Control", "no-store");
        server.send(200, "application/json", status_json());
    });
    server.on("/stw-cal/save", HTTP_POST, [&server]() { handle_save(server); });
    server.on("/stw-cal/cmd", HTTP_POST, [&server]() {
        const String c = server.arg("c");
        if (c == "start") stw_run_start();
        else if (c == "next") stw_run_next();
        else if (c == "save") stw_run_save();
        else if (c == "retry") stw_run_retry();
        else if (c == "cancel") stw_run_cancel();
        server.send(200, "application/json", "{\"ok\":true}");
    });
}
