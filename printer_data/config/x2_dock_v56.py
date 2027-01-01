"""Sidewinder X2, bancada supervisionada. Ver LEIA-ME antes de usar."""
import math
import inspect
from time import monotonic

class X2Dock:
    def __init__(self, config):
        self.p = config.get_printer()
        self.g = self.p.lookup_object('gcode')
        self.g.register_command("XDOCK_CICLO", self.cycle,
                                desc="Ensaio supervisionado do dock X2")

        self.g.register_command("XDOCK_TEMPOS", self.bench,
                                desc="Compara leituras com a máquina parada")

        # PA0 físico: o teste com !PA0 mostrou pressão em nível baixo.
        # Registrar SEM inversão para exigir um primeiro nível alto real.
        self.free = False
        self.tripped = False
        self.closed = config.getfloat("angulo_fechado", 0., minval=0., maxval=140.)
        self.opened = config.getfloat("angulo_aberto", 95., minval=0., maxval=140.)
        if not (0 <= self.closed < self.opened <= 140):
            raise config.error("X2: confira os ângulos do servo")
        self.default_speed = config.getfloat("velocidade_busca", 3., minval=0.5, maxval=15.)
        self.drop_speed = config.getfloat("velocidade_devolucao", 3., minval=0.5, maxval=15.)
        self.drop_z = config.getfloat("z_devolucao", 4.5, minval=4.0, maxval=7.5)
        self.auto = config.getboolean("g28_livre150", False)
        self.native = None
        self.validated = config.getboolean("geometria_conferida", False)
        if not all(map(math.isfinite, (self.default_speed,self.drop_speed,self.drop_z))):
            raise config.error("X2: parâmetros não finitos")
        buttons = self.p.load_object(config, "buttons")
        buttons.register_buttons(["PA0"], self.limit_event)
        self.p.register_event_handler("klippy:ready", self.ready)
        self.g.register_command("XDOCK_PA0", self.limit_status,
                                desc="Estado da proteção PA0, sem movimento")

    def auto_home(self, cmd):
        self.guard()
        params = cmd.get_command_parameters()
        axes = set(params) - {"G", "N", "*"}
        if axes and axes <= {"X","Y"}:
            return self.native(cmd)
        self.check(not axes or axes == {"X","Y","Z"},
                   "use G28 completo para o dock ou G28 X Y")
        self.run("XDOCK_HOME PROBE=DOCK PARTIDA=LIVRE150 BUSCA=6 DEVOLUCAO=10")

    def ready(self):
        r = self.p.get_reactor()
        r.register_callback(self.startup_check, r.monotonic() + 2.)
        if self.auto:
            safe = self.p.lookup_object("safe_z_home", None)
            old = self.g.register_command("G28", None)
            if not old or safe is None or getattr(old, "__self__", None) is not safe:
                if old:
                    self.g.register_command("G28", old)
                self.trip("G28 incompatível com safe_z_home")
                return
            self.native = old
            self.g.register_command("G28", self.auto_home)

    def startup_check(self, eventtime):
        if not self.free and not self.p.is_shutdown():
            self.trip("PA0 sem sinal de repouso na partida")

    def trip(self, reason):
        self.tripped = True
        self.free = False
        self.p.invoke_shutdown("X2 PARADA: " + reason)

    def limit_event(self, eventtime, level):
        # Callback do reactor: não esperar pela fila ou pelo mutex de G-code.
        if not level:
            self.trip("fim de curso Z acionado (PA0)")
        elif not self.tripped:
            self.free = True

    def guard(self):
        self.check(self.free and not self.tripped and not self.p.is_shutdown(),
                   "PA0 não liberado ou parada ativa")

    def configured_z_offset(self):
        value = self.status("configfile")["settings"].get("probe", {}).get("z_offset")
        try:
            offset = float(value)
        except (ValueError, TypeError):
            raise self.g.error("X2: confira z_offset em [probe]")
        self.check(math.isfinite(offset) and 0. < offset < 10.,
                   "z_offset inválido para esta X2: deve ser positivo e menor que o z_hop de 10 mm")
        self.g.respond_info("X2: [probe] z_offset = %.6f mm" % offset)

    def limit_status(self, cmd):
        self.guard()
        self.g.respond_info("X2 v5.6: PA0 LIVRE | monitor global por software ativo")

    def run(self, lines):
        for line in lines.splitlines():
            self.guard()
            if self.native and line in ("G28 X Y", "G28 Z"):
                axes = {axis:"0" for axis in line.split()[1:]}
                self.native(self.g.create_gcode_command("G28", line, axes))
            else:
                self.g.run_script_from_command(line)
            self.guard()

    def bench(self, cmd):
        self.check(not self.status("virtual_sdcard")["is_active"]
                   and not self.status("pause_resume")["is_paused"],
                   "impressão ativa ou pausada")
        sensor, _, _ = self.interface()
        tool = self.p.lookup_object("toolhead")
        reactor = self.p.get_reactor()
        try:
            mcu = sensor.get_mcu()
            now = lambda: mcu.estimated_print_time(reactor.monotonic())
            read = sensor.query_endstop
            now()
        except AttributeError as exc:
            raise self.g.error("X2: interface de diagnóstico indisponível: %s" % exc)
        self.run("M400")
        reference = None
        for i in range(3):
            start = monotonic()
            self.run("M400")
            t = monotonic()
            self.run("QUERY_PROBE")
            state = self.status("probe")["last_query"]
            u = monotonic()
            if reference is None:
                reference = state
            stamp = tool.get_last_move_time()
            lead = stamp - now()
            scheduled = read(stamp)
            v = monotonic()
            immediate = read(now())
            w = monotonic()
            self.check(state == reference == scheduled == immediate,
                       "leituras divergentes; repita sem tocar no sensor")
            self.g.respond_info(
                "X2 %d/3 %s | M400 %.1f ms | QUERY %.1f ms | Python agendado %.1f ms | "
                "Python atual %.1f ms | avanço do relógio de movimento %.1f ms"
                % (i+1, "TRIGGERED" if state else "open", 1000*(t-start),
                   1000*(u-t), 1000*(v-u), 1000*(w-v), 1000*lead))

    def status(self, name):
        return self.p.lookup_object(name).get_status(self.p.get_reactor().monotonic())

    def check(self, condition, message):
        if not condition:
            raise self.g.error("X2: " + message)

    def direct(self):
        # Usar somente após M400 e sem movimentos entre leituras.
        sensor = self.p.lookup_object("probe").mcu_probe.mcu_endstop
        mcu = sensor.get_mcu()
        stamp = mcu.estimated_print_time(self.p.get_reactor().monotonic())
        self.check(math.isfinite(stamp) and not self.p.is_shutdown(), "MCU indisponível")
        start = monotonic()
        value = sensor.query_endstop(stamp)
        elapsed = monotonic() - start
        self.check(value in (0, 1) and not self.p.is_shutdown(), "leitura inválida da MCU")
        self.read_count += 1
        self.read_time += elapsed
        return bool(value)

    def signal(self):
        self.run("M400")
        return self.direct()

    def expect(self, triggered, confirm=False):
        before = monotonic()
        self.check(self.signal() == triggered, "sinal do probe inesperado")
        first = monotonic()
        if confirm:
            # A primeira leitura já esperou o fim do movimento (M400).
            # Sem movimento entre as duas consultas.
            r = self.p.get_reactor()
            deadline = r.monotonic() + 0.050
            r.pause(deadline)
            self.check(not self.p.is_shutdown() and r.monotonic() >= deadline,
                       "confirmação interrompida")
            second = monotonic()
            self.check(self.direct() == triggered,
                       "sinal instável no dock")
            self.last_confirm = (first-before, second-first, monotonic()-second)

    def get_status(self, eventtime):
        return {"angulo_fechado": self.closed, "angulo_aberto": self.opened}

    def dock(self, returning=False):
        # De XY=0,0 ou do centro, a aproximação dura mais de 1,3 s.
        feed = 7200
        self.run(f"SET_SERVO SERVO=meu_servo ANGLE={self.opened:g}\nG1 X290.5 Y162.8 F%d" % feed)

    def close(self):
        # Antes do home XY ainda não conhecemos a posição do carro.
        self.run(f"SET_SERVO SERVO=meu_servo ANGLE={self.closed:g}\nG4 P300\nSET_SERVO SERVO=meu_servo WIDTH=0\nM400")

    def center(self, returning=False):
        # Iniciar o recolhimento somente depois da saída por X250.
        # Até o centro são >=100 mm a 120 mm/s, mantendo o PWM por >=0,83 s.
        target = "X150 Y150 Z18" if returning else "X122.75 Y162.8"
        self.run(f"SET_SERVO SERVO=meu_servo ANGLE={self.closed:g}\nG1 %s F7200\n"
                 "SET_SERVO SERVO=meu_servo WIDTH=0" % target)
        self.expect(returning)

    def interface(self):
        try:
            sensor = self.p.lookup_object("probe").mcu_probe.mcu_endstop
            names = [s.get_name() for s in sensor.get_steppers()]
            self.check(names == ["stepper_z"], "vínculo motor/sensor inesperado: %r" % names)
            home = self.p.lookup_object("homing").manual_home
            inspect.signature(home).bind(None, [], [], 1., probe_pos=True,
                                         triggered=False, check_triggered=True)
            inspect.signature(sensor.home_start).bind(0.,0.,1,0.,triggered=False)
            reset = self.p.lookup_object("gcode_move").reset_last_position
            inspect.signature(reset).bind()
        except (AttributeError, TypeError, ValueError) as e:
            raise self.g.error("X2: interface incompatível: %s" % e)
        return sensor, home, reset

    def search(self, speed=1., origin=25, livre=False):
        self.check((origin == 175 if livre else 25 <= origin <= 164), "referência provisória inválida")
        self.check(.5 <= speed <= 15., "velocidade de captura inválida")
        sensor, home, reset = self.interface()
        tool = self.p.lookup_object("toolhead")
        self.expect(True)
        pos = list(tool.get_position())
        self.check(all(abs(a-b)<.01 for a,b in zip(pos[:3],(290.5,162.8,origin))),
                   "posição inicial do dock incorreta")
        ready = monotonic()
        self.guard()
        # Z provisório é o limite inferior da faixa declarada.
        # PC2 interrompe ambos os trechos. No primeiro NÃO esperamos contato.
        self.check(not livre or speed <= 6., "LIVRE150 limitado a 6 mm/s")
        if speed > 6.:
            pos[2] = 16.
            self.g.respond_info("X2: aproximação %.2f mm/s até Z16 provisório | captura 6 mm/s" % speed)
            self.guard()
            home(tool, [(sensor, "probe")], pos, speed, probe_pos=True,
                 triggered=False, check_triggered=False)
            self.guard()
            reset()
            pos = list(tool.get_position())
            self.check(abs(pos[2]-16.) <= .01,
                       "parada antecipada na aproximação. Confira PC2 e altura inicial")
            self.expect(True)
            speed = 6.
        # Piso lógico 6 mm, se a faixa informada e o deslocamento estiverem corretos.
        # Em LIVRE150 a coordenada é fictícia, sem piso físico garantido.
        pos[2] = 11. if livre else 6.
        self.guard()
        home(tool, [(sensor, "probe")], pos, speed, probe_pos=True,
             triggered=False, check_triggered=True)
        reset()
        stopped = monotonic()
        z = tool.get_position()[2]
        self.guard()
        if livre:
            self.check(8. <= origin-z <= 164.01, "captura fora do curso LIVRE150")
        else:
            self.check(5.99 <= z <= 13., "captura fora da janela esperada perto de Z10")
        self.expect(False, confirm=True)
        self.g.respond_info("X2: captura após %.3f mm de descida" % (origin-z))
        if livre:
            # Subir 6 mm relativos antes de sair. Z real somente após G28 Z.
            self.run("SET_KINEMATIC_POSITION Z=12")
        checked = monotonic()
        self.run("G1 Z18 F1200")
        self.expect(False)
        return ready, stopped, checked, monotonic()

    def report_pick(self, xy, ready, stopped, checked, raised, picked):
        self.g.respond_info(
            "X2: confirmação da captura: M400 + leitura 1 %.3fs | intervalo %.3fs | leitura 2 %.3fs"
            % self.last_confirm)
        self.g.respond_info(
            "X2: ida ao dock e leitura %.3fs | busca inversa %.3fs | "
            "confirmação %.3fs | subida e leitura %.3fs | saída, centro e leitura %.3fs"
            % (ready-xy, stopped-ready, checked-stopped, raised-checked, picked-raised))

    def measure(self):
        # Sinal conferido em center() imediatamente antes deste comando.
        self.run("G28 Z")
        self.expect(False)
        homed = monotonic()
        self.run("PROBE SAMPLES=3 SAMPLES_RESULT=average SAMPLES_TOLERANCE=0.025 SAMPLES_TOLERANCE_RETRIES=0\nM400")
        sampled = monotonic()
        s = self.status("probe")
        err = s["last_probe_position"][2]
        self.check(math.isfinite(err) and abs(err) <= .10, "desvio da média maior que 0,10 mm")
        z = self.status("toolhead")["position"][2]
        self.run("SET_KINEMATIC_POSITION Z=%.6f" % (z-err))
        self.g.respond_info("X2: correcao aplicada ao Z = %+.5f mm" % -err)
        self.run("G1 Z18 F1200")
        self.expect(False)

        return homed, sampled

    def cycle(self, cmd):
        self.read_count = 0
        self.read_time = 0.0
        mode = cmd.get("MODO", "LER").upper()
        self.check(mode in ("LER","CAPTURA","COMPLETO"), "modo inválido")
        speed = cmd.get_float("BUSCA", self.default_speed)
        down = cmd.get_float("DEVOLUCAO", self.drop_speed)
        self.check(math.isfinite(speed) and .5 <= speed <= 15., "BUSCA de 0.5 a 15 mm/s")
        self.check(math.isfinite(down) and .5 <= down <= 15., "DEVOLUCAO de 0.5 a 15 mm/s")
        self.guard()
        self.interface()
        if mode == "LER":
            self.limit_status(cmd)
            self.configured_z_offset()
            self.run("M400\nQUERY_PROBE")
            initial = self.status("probe")["last_query"]
            self.expect(initial, confirm=True)
            self.g.respond_info("X2 PC2: " + ("TRIGGERED" if initial else "open"))
            return
        self.check(self.validated, "confira PA0 e a geometria no LEIA-ME antes de habilitar o ciclo")
        location = cmd.get("PROBE", "").upper()
        self.check(location in ("DOCK","CARRO"), "confirme visualmente PROBE=DOCK ou PROBE=CARRO")
        parked = location == "DOCK"
        self.check(parked or mode == "COMPLETO", "CARRO requer MODO=COMPLETO")
        band = cmd.get("PARTIDA", "").upper()
        initial = cmd.get("ZINICIAL", None)
        livre = band == "LIVRE150" and initial is None
        if livre:
            self.check(parked, "LIVRE150 requer PROBE=DOCK")
            speed = min(speed, 6.)
            lower = 150.  # referência fictícia superior para limitar o curso
        elif initial is not None:
            self.check(band in ("","MEDIDA_MM","LIVRE150"), "não misture faixa e altura")
            z0 = cmd.get_float("ZINICIAL")
            self.check(math.isfinite(z0) and 0 <= z0 <= 150, "ZINICIAL medido de 0 a 150 mm")
            lower = max(0., z0-1.)
        else:
            self.check(band in ("MEDIDA","FAIXA17A19"), "informe ZINICIAL medido (+/-1 mm); busca cega desativada")
            lower = 10. if band=="MEDIDA" else 17.
        # O z_hop de G28 XY já fornece os primeiros 10 mm.
        origin = max(20., lower+10.) + (5. if parked else 0.)
        if livre:
            origin = 175.
            self.g.respond_info("X2 LIVRE150: subida 25 mm | busca %.2f mm/s | devolução %.2f mm/s | PC2 desconectado pode causar colisão antes de PA0" % (speed, down))
        else:
            if parked:
                self.g.respond_info("X2: subida total %.2f mm antes do dock | Z provisório %.2f"
                                    % (origin-lower, origin))
            self.g.respond_info("X2: partida %.2f..%.2f | busca %.2f | devolução %.2f mm/s a Z%.2f"
                                % (lower,lower+2.,speed,down,self.drop_z))
        t = self.status("toolhead")
        self.check(not t['homed_axes'], "inicie sem eixos referenciados")
        self.check(not self.status("virtual_sdcard")["is_active"] and
                   not self.status("pause_resume")["is_paused"], "impressão ativa ou pausada")
        cfg = self.status("configfile")
        c = cfg["settings"]
        raw = cfg["config"]
        self.configured_z_offset()
        h = c["safe_z_home"]
        self.check(raw["stepper_z"]["endstop_pin"] == "probe:z_virtual_endstop"
                   and h["z_hop"] == 10 and not h.get("move_to_previous",False)
                   and tuple(float(v) for v in raw["safe_z_home"]["home_xy_position"].split(",")) == (122.75,162.8)
                   and raw["servo meu_servo"]["pin"] == "PC3"
                   and raw["probe"]["pin"] == "^PC2", "configuração diferente da prevista")
        m = self.status("gcode_move")
        self.check(not any(m["homing_origin"][:3]) and abs(m["speed_factor"]-1)<.00001,
                   "use offsets nulos e velocidade 100%")
        self.check(all(abs(a-b)<.001 for a,b in zip(m["gcode_position"][:3],t["position"][:3])),
                   "diferença de coordenadas, verifique G92 e malha")
        start = monotonic()
        self.expect(parked, confirm=True)
        self.expect(parked)
        try:
            self.run("G90\nBED_MESH_CLEAR")
            self.close()
            self.run("G28 X Y\nM400")
            self.check(set(self.status("toolhead")["homed_axes"]) == set("xy"), "erro no home XY")
            self.run("SET_KINEMATIC_POSITION Z=%.5f" % (lower+10.))
            if origin > lower+10.:
                self.run("G1 Z%.5f F600\nM400" % origin)
                self.check(abs(self.status("toolhead")["position"][2]-origin) < .01,
                           "Z provisório incorreto antes da aproximação")
            self.run("SET_VELOCITY_LIMIT ACCEL=550 SQUARE_CORNER_VELOCITY=5")
            xy = monotonic()
            self.expect(parked)
            if parked:
                self.dock()
                ready, stopped, checked, raised = self.search(speed, origin, livre)
                self.run("G1 X250 Y162.8 F6000")
                self.center()
            else:
                self.run("G1 X122.75 Y162.8 F3600")
                self.expect(False, confirm=True)
            picked = monotonic()
            if mode == "CAPTURA":
                self.run("M84")
                self.report_pick(xy, ready, stopped, checked, raised, picked)
                self.g.respond_info("X2: captura concluída. Motores desligados. Remova o probe manualmente.")
                return
            homed, sampled = self.measure()
            measured = monotonic()
            self.dock(returning=True)
            self.expect(False)
            arrived = monotonic()
            self.run("G1 Z%.3f F%.2f\nG4 P350" % (self.drop_z, down*60.))
            self.expect(False)
            self.run("G1 X250 Y162.8 F3600")
            # Verificar a separação antes de recolher o braço. Reconfirmar no centro.
            self.expect(True)
            released = monotonic()
            # Subir Z durante o retorno apenas depois de sair do dock.
            self.center(returning=True)
            end = monotonic()
            if parked:
                self.report_pick(xy, ready, stopped, checked, raised, picked)
            self.g.respond_info(
                "X2: início e XY %.2fs | captura e ida ao centro %.2fs | "
                "Z e média %.2fs | devolução e retorno %.2fs | total %.2fs"
                % (xy-start, picked-xy, measured-picked, end-measured, end-start))
            self.g.respond_info(
                "X2: G28 Z e verificação %.2fs | três toques %.2fs | correção e subida %.2fs"
                % (homed-picked, sampled-homed, measured-sampled))
            self.g.respond_info(
                "X2: ida ao dock %.2fs | descida, assentamento e saída até X250 %.2fs | retorno XYZ %.2fs"
                % (arrived-measured, released-arrived, end-released))
            self.g.respond_info("X2: %d leituras diretas | consultas sem M400 %.1f ms | média %.1f ms"
                                % (self.read_count, self.read_time*1000,
                                   self.read_time*1000/self.read_count))
            self.g.respond_info("X2: ciclo concluído. Confira o dock visualmente.")
        except Exception:
            if not self.p.is_shutdown():
                self.trip("ciclo interrompido, inspecione o mecanismo")
            raise
        finally:
            if not self.p.is_shutdown():
                self.run("SET_VELOCITY_LIMIT ACCEL=%f SQUARE_CORNER_VELOCITY=%f" %
                         (t["max_accel"], t["square_corner_velocity"]))
                if not m['absolute_coordinates']:
                    self.run("G91")

def load_config(config):
    return X2Dock(config)
