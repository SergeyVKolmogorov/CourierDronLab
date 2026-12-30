from pathlib import Path
import subprocess,sys,signal,json
from playwright.sync_api import sync_playwright
p=Path(__file__).resolve().parents[1]
log=open(p/'MAP_CONTRACT_RUN_025.log','w');procs=[];results=[]
stub="""window.DG={then:fn=>fn(),map:(id,options)=>{const handlers={};let zoom=options.zoom;return {on:(name,fn)=>{handlers[name]=fn;},getZoom:()=>zoom,setZoom:z=>{zoom=z;handlers.zoomend?.();},panTo:(ll,opts)=>{window.lastPan={ll,opts};},removeLayer:()=>{}};},marker:ll=>({addTo(){return this},bindPopup(){return this},getLatLng(){return {lat:ll[0],lng:ll[1]}}}),circleMarker:ll=>({addTo(){return this},bindPopup(){return this}}),polyline:ll=>({addTo(){return this},getLatLngs(){return ll}})};"""
try:
 procs=[subprocess.Popen([sys.executable,'-m','fpvlab.server','--port','15240'],cwd=p,stdout=log,stderr=log),subprocess.Popen([sys.executable,'-m','fpvlab.web','--port','15240','--http-port','8240'],cwd=p,stdout=log,stderr=log)]
 with sync_playwright() as pw:
  browser=pw.chromium.launch(args=['--no-sandbox']);page=browser.new_page(viewport={'width':1440,'height':1000});page.route('https://maps.api.2gis.ru/**',lambda route:route.fulfill(status=200,content_type='application/javascript',body=stub));page.goto('http://127.0.0.1:8240',wait_until='domcontentloaded');page.wait_for_function('online&&officeData',timeout=20000);fr=page.frames[1];fr.wait_for_function('map&&marker',timeout=10000)
  fr.evaluate('map.setZoom(15)');page.evaluate('renderDeck(current,online)');page.wait_for_timeout(400);assert fr.evaluate('map.getZoom()')==15;results.append('telemetry_and_follow_preserve_zoom')
  assert fr.evaluate('lastPan.opts.animate===false');results.append('pan_without_zoom_animation')
  # STATUS from operator remains visible, background polling does not replace it.
  page.locator('#cmd-STATUS').click();page.wait_for_function('[...jobs.values()].at(-1)?.done');assert 'Проверка' in page.locator('#lastservice').inner_text();results.append('explicit_operator_status_visible')
  page.evaluate('selectDrone(1)');page.wait_for_function('selectedDrone===null');assert fr.evaluate('map.getZoom()')==15;results.append('switch_to_empty_slot_preserves_zoom')
  page.evaluate('selectDrone(0)');page.wait_for_function("selectedDrone==='t1'&&online");assert fr.evaluate('map.getZoom()')==15;results.append('switch_back_preserves_zoom')
  assert abs(fr.evaluate('marker.getLatLng().lat')-page.evaluate('current.sensors.gnss.lat'))<.001;results.append('selected_drone_marker_contract')
  page.locator('#gismap').evaluate('el=>el.contentWindow.location.reload()');fr=page.frames[1];fr.wait_for_function('map&&map.getZoom()===15',timeout=10000);results.append('zoom_restored_after_iframe_reload')
  page.reload(wait_until='domcontentloaded');page.wait_for_function('online');fr=page.frames[1];fr.wait_for_function('map&&map.getZoom()===15',timeout=10000);results.append('zoom_restored_after_page_reload')
  browser.close()
finally:
 for proc in reversed(procs):
  if proc.poll() is None:proc.send_signal(signal.SIGINT)
 for proc in procs:
  try:proc.wait(timeout=5)
  except subprocess.TimeoutExpired:proc.kill();proc.wait()
 log.close();(p/'MAP_CONTRACT_TESTS_025.json').write_text(json.dumps({'scope':'Deterministic browser test with stubbed DG API; not a live 2GIS integration test','passed':results},ensure_ascii=False,indent=2))
print(json.dumps(results,ensure_ascii=False))
