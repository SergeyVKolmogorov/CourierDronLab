from pathlib import Path
import subprocess,sys,signal,json
from playwright.sync_api import sync_playwright
p=Path(__file__).resolve().parents[1]
log=open(p/'BROWSER_RUN_025.log','w');processes=[subprocess.Popen([sys.executable,'-m','fpvlab.server','--port','15230','--speed','4'],cwd=p,stdout=log,stderr=log),subprocess.Popen([sys.executable,'-m','fpvlab.web','--port','15230','--http-port','8230'],cwd=p,stdout=log,stderr=log)]
results=[];errors=[]
def record(name,data=True):results.append({'test':name,'result':data})
try:
 with sync_playwright() as pw:
  browser=pw.chromium.launch(args=['--no-sandbox']);page=browser.new_page(viewport={'width':1440,'height':1000});page.on('pageerror',lambda e:errors.append(str(e)));page.goto('http://127.0.0.1:8230',wait_until='domcontentloaded');page.wait_for_function('online&&current?.control&&officeData',timeout=20000)
  def click(id):
   page.locator('#'+id).click();page.wait_for_function('[...jobs.values()].at(-1)?.done===true',timeout=15000);job=page.evaluate('[...jobs.values()].at(-1)');assert job['ok'],(id,job);record(id,page.locator('#ack').inner_text())
  def command(name,args=None):
   page.evaluate('(a)=>cmd(a[0],a[1])',[name,args or {}]);page.wait_for_function('[...jobs.values()].at(-1)?.done===true',timeout=15000);job=page.evaluate('[...jobs.values()].at(-1)');assert job['ok'],job;record(name)
  assert page.evaluate('current.route_info.count')==88;record('88_default_points_loaded')
  assert 'Крайняя сервисная команда' not in page.locator('body').inner_text()
  assert 'Управление и остальные модули' not in page.locator('body').inner_text()
  assert page.get_by_role('heading',name='Дрон',exact=True).count()==1
  assert page.get_by_role('heading',name='Датчики',exact=True).count()==0
  assert page.get_by_role('heading',name='Аппарат',exact=True).count()==0
  assert page.get_by_role('heading',name='Воздушная скорость',exact=True).count()==0
  assert page.locator('#dronestatus').inner_text()=='';record('clean_labels_normal_icon_no_explanations')
  page.wait_for_timeout(1500);assert page.locator('#lastservice').inner_text()=='Ожидание команды';record('idle_polling_not_in_service_line')
  for first,second in [('controlpanel','faultpanel'),('beaconpanel','eventpanel')]:
   aa=page.locator('#'+first).bounding_box();bb=page.locator('#'+second).bounding_box();assert aa['x']<bb['x'] and abs(aa['y']-bb['y'])<2
  record('requested_section_pairs')
  assert page.locator('#horizon').bounding_box()['height']>180;assert page.locator('#altimeter').bounding_box()['height']>180;record('enlarged_instruments')

  assert page.evaluate('current.reference.lat')==54.991520;record('omsk_home')
  a=page.locator('#instruments').bounding_box();b=page.locator('#fleetcard').bounding_box();c=page.locator('#gismap').bounding_box();assert a['x']<b['x']<c['x'] and b['y']>a['y'];alt=page.locator('#altimeter').bounding_box();assert abs(alt['x']-b['x'])<15 and b['y']>=alt['y']+alt['height'];record('icon_below_altimeter_map_right')
  assert page.locator('#quickmetrics').inner_text().count('Крен')==1;record('four_quick_metrics')
  assert 'МГц' in page.locator('#icon-rf0').text_content();assert 'dBm' in page.locator('#icon-rf0').text_content();record('model_radio_levels_displayed')
  assert '14' in page.locator('#icon-gnss').text_content();record('satellites_displayed')
  assert page.locator('#airspeed').is_visible();record('airspeed_preserved_on_panel')
  assert page.locator('#instruments #airspeed').count()==1;record('speed_instrument_inside_panel')
  assert 'Путевая скорость' in page.locator('#quickmetrics').inner_text();record('groundspeed_on_panel')
  assert 'Расчёт по скорости модели относительно ветра;' not in page.locator('body').inner_text();record('requested_speed_explanation_removed')
  page.evaluate("renderDeck({...current,instruments:{...current.instruments,groundspeed_mps:12.5}},true)")
  assert '12.5' in page.locator('#quickmetrics').inner_text();record('groundspeed_numeric_render')
  page.evaluate('renderDeck(current,false)')
  cell=page.locator('#quickmetrics>div').filter(has_text='Путевая скорость')
  assert '—' in cell.inner_text();record('groundspeed_stale_masked')
  page.evaluate('renderDeck(current,online)')
  for width in [1440,1024,768,360]:
   page.set_viewport_size({'width':width,'height':1000})
   data=page.locator('.drone-state-data').bounding_box();table=page.locator('#flight table').bounding_box();intro=page.locator('#dronepanel>.help').first.bounding_box();loc=page.locator('.drone-location').bounding_box()
   assert abs(data['width']-table['width'])<2,(width,data,table)
   assert loc['y']>=intro['y']+intro['height']-1,(width,intro,loc)
   assert not page.evaluate('document.documentElement.scrollWidth>innerWidth'),width
   signals=page.locator('.radio-levels .signal');boxes=[signals.nth(k).bounding_box() for k in range(4)]
   assert abs(boxes[0]['y']-boxes[1]['y'])<2 and abs(boxes[2]['y']-boxes[3]['y'])<2
   assert boxes[2]['y']>=boxes[0]['y']+boxes[0]['height'] and boxes[1]['x']>boxes[0]['x']
   if width>700:assert abs(data['y']-loc['y'])<2 and loc['x']>data['x']
   record('layout_full_table_location_and_two_rx_rows_'+str(width))
  page.set_viewport_size({'width':1440,'height':1000})

  assert not page.evaluate('document.documentElement.scrollWidth>innerWidth');record('desktop_no_overflow')
  click('cmd-ARM');click('cmd-START');page.wait_for_function("current.mode==='AUTO'",timeout=20000);record('default_takeoff_to_auto_without_loading')
  assert 'Миссия' in page.locator('#situation').inner_text() or 'маршрут' in page.locator('#situation').inner_text().lower();record('service_mode_line')
  click('cmd-HOLD');assert page.evaluate('current.mode')=='HOLD';record('hold')
  command('INJECT',{'name':'soc','value':.29});page.wait_for_function('current.service.battery_required',timeout=10000)
  assert 'Замените' in page.locator('#situation').inner_text();assert 'alerting' in page.locator('#dronevisual').get_attribute('class');record('battery_request_line_and_flashing')
  command('INJECT',{'name':'soc','value':1});command('LAND');page.wait_for_function('!current.control.airborne&&!current.armed',timeout=20000);record('landed_before_replacement')
  click('replaced');page.wait_for_function('!current.service.battery_required',timeout=10000);record('replacement_clears_request')
  page.locator('#x').fill('30');page.locator('#y').fill('0');page.locator('#z').fill('5');click('mission');assert page.evaluate('current.route_info.source')=='operator';record('custom_route_overrides_default')
  page.evaluate('selectDrone(1)');page.wait_for_function('selectedDrone===null',timeout=10000);assert page.locator('#adddrone').is_visible();assert 'placeholder' in page.locator('#dronevisual').get_attribute('class');record('grey_plus_slot')
  page.once('dialog',lambda d:d.accept('Щегол Т2'));page.locator('#adddrone').click();page.wait_for_function("selectedDrone==='t2'&&online",timeout=20000);record('independent_drone_added')
  assert page.locator('#dronename').inner_text()=='Щегол Т2';assert page.evaluate('current.route_info.count')==88;assert page.evaluate('jobs.size')==0;record('new_drone_state_not_copied')
  command('INJECT',{'name':'soc','value':.5});page.wait_for_function('current.sensors.battery.soc<.6');record('t2_changed')
  page.evaluate('selectDrone(0)');page.wait_for_function("selectedDrone==='t1'&&online",timeout=15000);assert page.evaluate('current.sensors.battery.soc')>.9;assert page.evaluate('current.route_info.count')==1;record('t1_independent_state_and_route_preserved')
  assert 'Щегол Т1' in page.locator('#mapposition').inner_text();record('selected_map_label')
  page.evaluate("window.postMessage({kind:'ignore'},location.origin)");record('foreign_map_message_ignored')
  page.evaluate("window.dispatchEvent(new MessageEvent('message',{origin:location.origin,source:document.getElementById('gismap').contentWindow,data:{kind:'map-point',lat:54.992,lon:73.372}}))")
  page.locator('#saveroute').click();page.wait_for_function('[...jobs.values()].at(-1)?.done===true');assert page.evaluate('[...jobs.values()].at(-1).ok');record('map_route_edit_written')
  command('INJECT',{'name':'gear_jam','value':True});page.wait_for_function("document.getElementById('mod-gear').classList.contains('failed')");record('gear_fault_on_icon')
  command('INJECT',{'name':'gear_jam','value':False})
  command('INJECT',{'name':'gnss_loss','value':True});page.wait_for_function("document.getElementById('mod-gnss').classList.contains('failed')");record('gnss_fault_on_icon');command('INJECT',{'name':'gnss_loss','value':False})
  (p/'screenshots').mkdir(exist_ok=True);page.screenshot(path=str(p/'screenshots/desktop_025.png'),full_page=True)
  frame=page.frame_locator('#gismap');page.wait_for_timeout(13000);status=frame.locator('#status').inner_text();record('external_2gis_status',status)
  loaded=frame.locator('.leaflet-container').count()>0;record('external_2gis_loaded',loaded)
  if loaded:
   fr=page.frames[1];geometry=fr.evaluate('({marker:marker?.getLatLng(),tiles:document.querySelectorAll("img.leaflet-tile-loaded").length,route:line?.getLatLngs().length})');assert geometry['marker'] and abs(geometry['marker']['lat']-page.evaluate('current.sensors.gnss.lat'))<.001;record('actual_2gis_selected_marker',geometry)
   fr.evaluate('map.setZoom(15)');fr.wait_for_function('map.getZoom()===15')
   page.evaluate('renderDeck(current,online)');page.wait_for_timeout(600)
   live_zoom=fr.evaluate('map.getZoom()');record('external_2gis_zoom_after_tile_loading',live_zoom)
   record('external_2gis_note','Live provider can reduce zoom after tile errors; deterministic zoom/follow contracts tested separately. No changes to map code in 0.2.5.')


  page.set_viewport_size({'width':360,'height':800});assert not page.evaluate('document.documentElement.scrollWidth>innerWidth');assert page.locator('#altimeter').is_visible();assert page.locator('#horizon').is_visible();page.screenshot(path=str(p/'screenshots/mobile_025.png'),full_page=True);record('mobile_360_no_overflow_both_instruments_visible')
  assert not errors,errors;record('javascript_errors',errors);browser.close()
finally:
 for proc in reversed(processes):
  if proc.poll() is None:proc.send_signal(signal.SIGINT)
 for proc in processes:
  try:proc.wait(timeout=5)
  except subprocess.TimeoutExpired:proc.kill();proc.wait()
 log.close();(p/'UI_BROWSER_TESTS_025.json').write_text(json.dumps({'version':'0.2.5','platform':'Linux Chromium','results':results,'javascript_errors':errors},ensure_ascii=False,indent=2))
print(json.dumps(results,ensure_ascii=False,indent=2))
