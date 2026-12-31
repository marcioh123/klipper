"""Sidewinder X2, bancada supervisionada. Ver LEIA-ME antes de usar."""
import math
import inspect
from time import monotonic

class X2Dock:
    def __init__(self, config):
        self.p = config.get_printer()
        self.g = self.p.lookup_object('gcode')
        self.run = self.g.run_script_from_command
        self.g.register_command("XDOCK_CICLO", self.cycle,
                                desc="Ensaio supervisionado do dock X2")

        self.g.register_command("XDOCK_TEMPOS", self.bench,
                                desc="Compara leituras com a máquina parada")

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

    def dock(self, returning=False):
        # De XY=0,0 ou do centro, a aproximação dura mais de 1,3 s.
        feed = 7200
        self.run("SET_SERVO SERVO=meu_servo ANGLE=95\nG1 X290.5 Y162.8 F%d" % feed)

    def close(self):
        # Antes do home XY ainda não conhecemos a posição do carro.
        self.run("SET_SERVO SERVO=meu_servo ANGLE=9.5\nG4 P300\nSET_SERVO SERVO=meu_servo WIDTH=0\nM400")

    def center(self, returning=False):
        # Iniciar o recolhimento somente depois da saída por X250.
        # Até o centro são >=100 mm a 120 mm/s, mantendo o PWM por >=0,83 s.
        target = "X150 Y150 Z18" if returning else "X122.75 Y162.8"
        self.run("SET_SERVO SERVO=meu_servo ANGLE=9.5\nG1 %s F7200\n"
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

    def search(self, speed=1., origin=20):
        self.check(origin in (20, 27, 170), "referência provisória inválida")
        self.check(speed in (1.,3.,6.), "velocidade de captura inválida")
        sensor, home, reset = self.interface()
        tool = self.p.lookup_object("toolhead")
        self.expect(True)
        pos = list(tool.get_position())
        self.check(all(abs(a-b)<.01 for a,b in zip(pos[:3],(290.5,162.8,origin))),
                   "posição inicial do dock incorreta")
        # LIVRE150: coordenada superior fictícia para a busca, NÃO uma altura.
        # 150 + 20 - 11 = 159 mm. Sem proteção inferior independente.
        free = origin == 170
        pos[2] = 11. if free else 9.
        ready = monotonic()
        home(tool, [(sensor, "probe")], pos, speed, probe_pos=True,
             triggered=False, check_triggered=True)
        reset()
        stopped = monotonic()
        z = tool.get_position()[2]
        if free:
            distance = origin - z
            self.check(4.0 <= distance <= 159.01, "captura fora do curso previsto")
        else:
            self.check(8.99 <= z <= 16., "captura fora da faixa")
        self.expect(False, confirm=True)
        self.g.respond_info("X2: captura após %.3f mm de descida" % (origin-z))
        if free:
            # Descarta o referencial de busca. Atribuir 13 só para subir 5 mm.
            # G28 Z no centro irá obter a referência verdadeira.
            self.run("SET_KINEMATIC_POSITION Z=13")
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
        speed = cmd.get_int("BUSCA", 1)
        self.check(speed == 1 or (mode in ("CAPTURA","COMPLETO") and speed in (3,6)),
                   "Use BUSCA=1, BUSCA=3 ou BUSCA=6 em CAPTURA ou COMPLETO")
        self.interface()
        if mode == "LER":
            self.g.respond_info("X2 v4.3: interface de busca inversa detectada, motor stepper_z")
            self.run("M400\nQUERY_PROBE")
            initial = self.status("probe")["last_query"]
            self.expect(initial, confirm=True)
            self.g.respond_info("X2: " + ("TRIGGERED" if initial else "open"))
            self.g.respond_info("X2: teste parado: M400 + leitura 1 %.3fs | intervalo %.3fs | leitura 2 %.3fs" % self.last_confirm)
            return
        band = cmd.get("PARTIDA", "").upper()
        origins = {"MEDIDA":20, "FAIXA17A19":27, "LIVRE150":170}
        self.check(band in origins, "partida ausente ou inválida")
        origin = origins[band]
        self.g.respond_info("X2: busca no dock a %d mm/s" % speed)
        if origin != 20:
            self.check(speed in (3,6), "use BUSCA=3 ou BUSCA=6 nesta faixa")
        if origin == 170:
            self.g.respond_info("X2: Z inicial 0..150 declarado, subida total 20 mm. "
                                "Sem fim de curso de proteção. Falha de contato pode causar colisão.")
        else:
            self.g.respond_info("X2: partida declarada %d a %d mm, curso máximo %d mm"
                                % (origin-10, origin-8, origin-9))
        t = self.status("toolhead")
        self.check(not t['homed_axes'], "inicie sem eixos referenciados")
        self.check(not self.status("virtual_sdcard")["is_active"] and
                   not self.status("pause_resume")["is_paused"], "impressão ativa ou pausada")
        cfg = self.status("configfile")
        c = cfg["settings"]
        raw = cfg["config"]
        h = c["safe_z_home"]
        self.check(h["z_hop"] == 10 and not h.get("move_to_previous",False)
                   and tuple(float(v) for v in raw["safe_z_home"]["home_xy_position"].split(",")) == (122.75,162.8)
                   and c["probe"]["z_offset"] == 2.519
                   and raw["servo meu_servo"]["pin"] == "PA0"
                   and raw["probe"]["pin"] == "^PC2", "configuração diferente da prevista")
        m = self.status("gcode_move")
        self.check(not any(m["homing_origin"][:3]) and abs(m["speed_factor"]-1)<.00001,
                   "use offsets nulos e velocidade 100%")
        self.check(all(abs(a-b)<.001 for a,b in zip(m["gcode_position"][:3],t["position"][:3])),
                   "diferença de coordenadas, verifique G92 e malha")
        start = monotonic()
        self.expect(True, confirm=True)
        try:
            self.run("G90\nBED_MESH_CLEAR")
            self.close()
            self.run("G28 X Y\nM400")
            self.check(set(self.status("toolhead")["homed_axes"]) == set("xy"), "erro no home XY")
            if origin == 170:
                # safe_z_home já subiu 10 antes de XY. Subir mais 10 após XY.
                self.run("SET_KINEMATIC_POSITION Z=160\nG1 Z170 F600\nM400")
            else:
                self.run("SET_KINEMATIC_POSITION Z=%d" % origin)
            self.run("SET_VELOCITY_LIMIT ACCEL=550 SQUARE_CORNER_VELOCITY=5")
            xy = monotonic()
            self.dock()
            ready, stopped, checked, raised = self.search(speed, origin)
            self.run("G1 X250 Y162.8 F6000")
            self.center()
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
            self.run("G1 Z7.5 F900\nG4 P350\nG1 X250 Y162.8 F4800")
            # Verificar a separação antes de recolher o braço. Reconfirmar no centro.
            self.expect(True)
            released = monotonic()
            # Subir Z durante o retorno apenas depois de sair do dock.
            self.center(returning=True)
            end = monotonic()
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
            self.p.invoke_shutdown("X2: ciclo interrompido. Verifique a mecânica antes de reiniciar.")
            raise
        finally:
            if not self.p.is_shutdown():
                self.run("SET_VELOCITY_LIMIT ACCEL=%f SQUARE_CORNER_VELOCITY=%f" %
                         (t["max_accel"], t["square_corner_velocity"]))
                if not m['absolute_coordinates']:
                    self.run("G91")

def load_config(config):
    return X2Dock(config)
