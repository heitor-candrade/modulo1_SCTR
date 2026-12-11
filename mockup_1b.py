#!/usr/bin/env python3
"""
Módulo 1b: mockup de várias MUs imaginárias para testar o Módulo 2 sem placa.

Cada MU simulada manda exatamente o pacote combinado com o Módulo 2:

  {"URI":"99/1","idMU":2,"seq":17,"timestamp":1234567,
   "rms_fase_a":10.00,"rms_fase_b":10.00,"rms_fase_c":10.00,"pickup_ativo":false}

  - UDP broadcast para 255.255.255.255:5000 (mudável com --dest e --port)
  - 99/1 em NORMAL e PICKUP; 99/2 em TRIP e REARME
  - pickup_ativo = true em PICKUP e em TRIP (enquanto a corrente estiver alta)
  - 100 ms em NORMAL; 1 ms em PICKUP, TRIP e REARME; cauda de 500 ms a 1 ms
    ao voltar para NORMAL; envio imediato em toda mudança de estado
  - a mesma máquina de proteção do firmware: pickup 15 A, instantâneo 50 A,
    51 por tempo definido de 300 ms, dropout 95 %, rearme após 500 ms

Também escuta o 100/10 do Módulo 2 na porta 5002 e mostra o tempo desde o TRIP.
Com --abre-ms, o 100/10 "abre o disjuntor" daquela MU depois desse tempo
(a corrente vai a zero), o que fecha o laço do teste da 50BF.

Uso:
    python mockup_1b.py                          # MUs 2, 3 e 4, 10 A cada
    python mockup_1b.py --mus 2,3,4,5 --corrente 8
    python mockup_1b.py --iface-ip 192.168.1.20  # escolhe a placa de rede (Windows)
    python mockup_1b.py --abre-ms 60             # disjuntor abre 60 ms após o 100/10

Comandos (digite e Enter):
    lista                       estado, corrente e pacotes de cada MU
    i <id|todas> <A>            muda a corrente (ex.: i 3 12.5)
    transiente <id> [A] [ms]    sobe para A (20) por ms (150) e volta: PICKUP sem TRIP
    sobrecarga <id> [A]         corrente sustentada (25 A): TRIP pelo 51 em 300 ms
    curto <id> [A]              curto (90 A): TRIP pelo 50 quase na hora
    abre <id>                   disjuntor abre: corrente vai a 0
    fecha <id> [A]              disjuntor fecha: volta à corrente normal (10 A)
    emperra <id>                disjuntor não abre no 100/10 (testa a 50BF)
    solta <id>                  desfaz o emperra
    silencio <id> [ms]          MU para de transmitir (para sempre ou por ms)
    volta <id>                  MU volta a transmitir
    perde <id> <n>              descarta os próximos n pacotes (o seq pula)
    sair

Requer só Python 3.8+ (sem bibliotecas extras).
"""
import argparse
import json
import random
import socket
import sys
import threading
import time

# ---------------------------------------------------------------- parâmetros
I_PICKUP = 15.0          # A
I_INST = 50.0            # A
DROPOUT = 0.95           # histerese: abaixo de 14,25 A é corrente baixa
T_51 = 0.300             # s, tempo definido
T_REARME = 0.500         # s de corrente baixa para voltar a NORMAL
T_JANELA = 1.0 / 60.0    # o RMS real leva 1 ciclo para acompanhar um degrau
TX_NORMAL = 0.100        # s
TX_RAPIDO = 0.001        # s (PICKUP, TRIP, REARME e cauda)
T_CAUDA = 0.500          # s a 1 ms depois de voltar para NORMAL
TICK = 0.001             # passo da simulação

NORMAL, PICKUP, TRIP, REARME = "NORMAL", "PICKUP", "TRIP", "REARME"

T0 = time.perf_counter()
_print_lock = threading.Lock()


def agora():
    return time.perf_counter()


def log(msg):
    with _print_lock:
        print(f"[{agora() - T0:9.3f} s] {msg}", flush=True)


class MU:
    def __init__(self, id_mu, corrente, ruido):
        self.id = id_mu
        self.ruido = ruido
        self.i_base = corrente          # corrente "de carga" para o comando fecha
        self.i_alvo = corrente
        self.i_antes = corrente
        self.t_degrau = agora()
        self.estado = NORMAL
        self.t51 = 0.0                  # tempo acumulado do 51
        self.t_baixa = 0.0              # tempo de corrente baixa no REARME
        self.cauda_ate = 0.0
        self.seq = 0
        self.prox_tx = agora()
        self.t_trip = None
        self.silencio_ate = 0.0         # 0 = transmitindo; inf = para sempre
        self.perder = 0
        self.emperrado = False
        self.enviados = 0
        self.rms = corrente
        self.lock = threading.Lock()

    # --- corrente -----------------------------------------------------------
    def set_corrente(self, a):
        with self.lock:
            self.i_antes = self.rms
            self.i_alvo = max(0.0, float(a))
            self.t_degrau = agora()

    def _rms(self, t):
        """RMS de janela de 1 ciclo: rampa linear de 16,7 ms após cada degrau."""
        f = min(1.0, (t - self.t_degrau) / T_JANELA)
        base = self.i_antes + (self.i_alvo - self.i_antes) * f
        if base > 0 and self.ruido:
            base *= 1.0 + random.uniform(-self.ruido, self.ruido)
        return max(0.0, base)

    # --- máquina de proteção (mesma lógica do prot_fsm.c, passo de 1 ms) ---
    def _faixa(self, i):
        if i >= I_INST:
            return "INST"
        if i >= I_PICKUP:
            return "ACIMA"
        if i >= I_PICKUP * DROPOUT:
            return "HIST"
        return "BAIXA"

    def _vai(self, novo, motivo, t):
        log(f"MU {self.id}: {self.estado:7s} -> {novo:7s} ({motivo}, {self.rms:.2f} A)")
        if self.estado in (PICKUP, REARME) and novo == NORMAL:
            self.cauda_ate = t + T_CAUDA
        if novo == PICKUP:
            self.t51 = 0.0
        if novo == TRIP:
            self.t_trip = t
        if novo == REARME:
            self.t_baixa = 0.0
        self.estado = novo
        return True

    def passo(self, t, dt):
        """Atualiza RMS e máquina; devolve True se o estado mudou."""
        with self.lock:
            self.rms = self._rms(t)
            fx = self._faixa(self.rms)
            e = self.estado
            if fx == "INST" and e != TRIP:
                return self._vai(TRIP, "50 instantaneo", t)
            if e == NORMAL:
                if fx == "ACIMA":
                    return self._vai(PICKUP, "I acima do pickup", t)
            elif e == PICKUP:
                if fx == "BAIXA":
                    return self._vai(NORMAL, "transiente", t)
                if fx == "ACIMA":
                    self.t51 += dt          # na histerese o cronômetro congela
                    if self.t51 >= T_51:
                        return self._vai(TRIP, "51 tempo definido", t)
            elif e == TRIP:
                if fx == "BAIXA":
                    return self._vai(REARME, "corrente baixa", t)
            elif e == REARME:
                if fx == "ACIMA":
                    return self._vai(PICKUP, "religou sobre a falta", t)
                if fx == "BAIXA":
                    self.t_baixa += dt
                    if self.t_baixa >= T_REARME:
                        return self._vai(NORMAL, "rearme", t)
                else:
                    self.t_baixa = 0.0
            return False

    # --- política de envio ---------------------------------------------------
    def periodo(self, t):
        if self.estado == NORMAL:
            return TX_RAPIDO if t < self.cauda_ate else TX_NORMAL
        return TX_RAPIDO

    def pacote(self, t, com_seq):
        with self.lock:
            uri = "99/2" if self.estado in (TRIP, REARME) else "99/1"
            pickup = self.estado == PICKUP or (
                self.estado == TRIP and self.rms >= I_PICKUP * DROPOUT)
            i = round(self.rms, 2)
            p = {"URI": uri, "idMU": self.id}
            if com_seq:
                p["seq"] = self.seq
            p["timestamp"] = int((t - T0) * 1e6)
            p["rms_fase_a"] = i
            p["rms_fase_b"] = i
            p["rms_fase_c"] = i
            p["pickup_ativo"] = pickup
            self.seq = (self.seq + 1) & 0xFFFFFFFF
        return json.dumps(p, separators=(",", ":")).encode()


# ------------------------------------------------------------- envio na rede
def laco_envio(mus, sock, destino, com_seq, parar):
    prox = agora()
    t_ant = prox
    while not parar.is_set():
        t = agora()
        dt = t - t_ant
        t_ant = t
        for mu in mus.values():
            mudou = mu.passo(t, dt)
            transmitindo = t >= mu.silencio_ate
            if mudou:
                mu.prox_tx = t                       # transição sai na hora
            if transmitindo and t >= mu.prox_tx:
                dado = mu.pacote(t, com_seq)
                if mu.perder > 0:
                    mu.perder -= 1                   # seq já avançou: aparece o buraco
                else:
                    try:
                        sock.sendto(dado, destino)
                        mu.enviados += 1
                    except OSError as e:
                        log(f"erro de envio: {e}")
                per = mu.periodo(t)
                mu.prox_tx += per                    # grade fixa, sem deriva
                if mu.prox_tx < t - per:             # atrasou demais: realinha sem rajada
                    mu.prox_tx = t + per
        prox += TICK
        espera = prox - agora()
        if espera > 0:
            time.sleep(espera)
        else:
            prox = agora()                           # PC atrasou: não acumula passos


# --------------------------------------------------- 100/10 vindo do Módulo 2
def laco_100_10(mus, porta, abre_ms, parar):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        s.bind(("", porta))
    except OSError as e:
        log(f"nao consegui escutar a porta {porta} ({e}); 100/10 desativado")
        return
    s.settimeout(0.2)
    log(f"escutando 100/10 na porta {porta}")
    while not parar.is_set():
        try:
            dado, (ip, _) = s.recvfrom(2048)
        except socket.timeout:
            continue
        except OSError:
            continue
        t = agora()
        try:
            p = json.loads(dado)
        except ValueError:
            log(f"pacote invalido de {ip} na {porta}: {dado[:60]!r}")
            continue
        if p.get("URI") != "100/10":
            log(f"ignorado de {ip}: {p}")
            continue
        mu = mus.get(int(p.get("idMU", -1)))
        if mu is None:
            log(f"100/10 de {ip} para idMU {p.get('idMU')}, que nao existe no mockup")
            continue
        atraso = f"{(t - mu.t_trip) * 1000:.1f} ms apos o TRIP" if mu.t_trip else "sem TRIP"
        log(f"100/10 de {ip} para MU {mu.id} (comando {p.get('comando')}), {atraso}, estado {mu.estado}")
        if abre_ms is not None:
            if mu.emperrado:
                log(f"MU {mu.id}: disjuntor EMPERRADO, nao abre (50BF deve atuar)")
            else:
                threading.Timer(abre_ms / 1000.0, abrir, (mu,)).start()


def abrir(mu):
    mu.set_corrente(0.0)
    log(f"MU {mu.id}: disjuntor aberto, corrente -> 0 A")


# ------------------------------------------------------------------ comandos
def alvo(mus, txt):
    if txt == "todas":
        return list(mus.values())
    mu = mus.get(int(txt))
    if mu is None:
        raise ValueError(f"MU {txt} nao existe (MUs: {', '.join(map(str, mus))})")
    return [mu]


def listar(mus):
    with _print_lock:
        print(f"{'MU':>3} {'estado':8} {'I (A)':>8} {'seq':>8} {'enviados':>9}  obs")
        t = agora()
        for mu in mus.values():
            obs = []
            if t < mu.silencio_ate:
                obs.append("em silencio")
            if mu.emperrado:
                obs.append("disjuntor emperrado")
            print(f"{mu.id:>3} {mu.estado:8} {mu.rms:8.2f} {mu.seq:8d} {mu.enviados:9d}  {', '.join(obs)}")


def executa(linha, mus):
    a = linha.split()
    if not a:
        return True
    c = a[0].lower()
    if c in ("sair", "quit", "exit"):
        return False
    if c in ("lista", "status"):
        listar(mus)
    elif c == "i":
        for mu in alvo(mus, a[1]):
            mu.set_corrente(float(a[2]))
        log(f"corrente de {a[1]} -> {float(a[2]):.2f} A")
    elif c == "transiente":
        mu = alvo(mus, a[1])[0]
        amp = float(a[2]) if len(a) > 2 else 20.0
        ms = float(a[3]) if len(a) > 3 else 150.0
        volta = mu.i_alvo
        mu.set_corrente(amp)
        threading.Timer(ms / 1000.0, mu.set_corrente, (volta,)).start()
        log(f"MU {mu.id}: transiente de {amp:.1f} A por {ms:.0f} ms")
    elif c in ("sobrecarga", "curto"):
        mu = alvo(mus, a[1])[0]
        amp = float(a[2]) if len(a) > 2 else (25.0 if c == "sobrecarga" else 90.0)
        mu.set_corrente(amp)
        log(f"MU {mu.id}: {c} de {amp:.1f} A")
    elif c == "abre":
        for mu in alvo(mus, a[1]):
            abrir(mu)
    elif c == "fecha":
        for mu in alvo(mus, a[1]):
            mu.set_corrente(float(a[2]) if len(a) > 2 else mu.i_base)
            log(f"MU {mu.id}: disjuntor fechado, {mu.i_alvo:.2f} A")
    elif c in ("emperra", "solta"):
        for mu in alvo(mus, a[1]):
            mu.emperrado = c == "emperra"
            log(f"MU {mu.id}: disjuntor {'emperrado' if mu.emperrado else 'normal'}")
    elif c == "silencio":
        ms = float(a[2]) if len(a) > 2 else None
        for mu in alvo(mus, a[1]):
            mu.silencio_ate = agora() + ms / 1000.0 if ms else float("inf")
            log(f"MU {mu.id}: em silencio" + (f" por {ms:.0f} ms" if ms else ""))
    elif c == "volta":
        for mu in alvo(mus, a[1]):
            mu.silencio_ate = 0.0
            mu.prox_tx = agora()
            log(f"MU {mu.id}: transmitindo de novo")
    elif c == "perde":
        for mu in alvo(mus, a[1]):
            mu.perder = int(a[2])
            log(f"MU {mu.id}: descartando os proximos {mu.perder} pacotes")
    else:
        log("comando desconhecido; veja a lista no topo do arquivo")
    return True


def main():
    ap = argparse.ArgumentParser(description="Mockup do Módulo 1b (várias MUs simuladas)")
    ap.add_argument("--mus", default="2,3,4", help="idMU das MUs simuladas (ex.: 2,3,4)")
    ap.add_argument("--corrente", type=float, default=10.0, help="corrente inicial em A")
    ap.add_argument("--dest", default="255.255.255.255", help="IP de destino (broadcast)")
    ap.add_argument("--port", type=int, default=5001, help="porta dos 99/x")
    ap.add_argument("--ack-port", type=int, default=5002, help="porta onde chega o 100/10")
    ap.add_argument("--iface-ip", help="IP desta máquina na rede do switch (escolhe a placa de rede)")
    ap.add_argument("--abre-ms", type=float, help="abre o disjuntor este tempo após o 100/10")
    ap.add_argument("--sem-seq", action="store_true", help="não manda o campo seq")
    ap.add_argument("--ruido", type=float, default=0.005, help="ruído relativo do RMS (0,5 %%)")
    ap.add_argument("--roteiro", help="arquivo com um comando por linha ('espera <ms>' para pausar)")
    args = ap.parse_args()

    ids = [int(x) for x in args.mus.split(",") if x.strip()]
    mus = {i: MU(i, args.corrente, args.ruido) for i in ids}

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    if args.iface_ip:
        sock.bind((args.iface_ip, 0))

    parar = threading.Event()
    threading.Thread(target=laco_envio, args=(mus, sock, (args.dest, args.port), not args.sem_seq, parar),
                     daemon=True).start()
    threading.Thread(target=laco_100_10, args=(mus, args.ack_port, args.abre_ms, parar), daemon=True).start()

    log(f"mockup 1b: MUs {ids} a {args.corrente:.1f} A -> {args.dest}:{args.port}"
        + (f" saindo por {args.iface_ip}" if args.iface_ip else ""))
    log("digite 'lista' ou um comando (curto 2, abre 2, ...); 'sair' termina")

    try:
        if args.roteiro:
            for linha in open(args.roteiro, encoding="utf-8"):
                linha = linha.split("#")[0].strip()
                if not linha:
                    continue
                log(f"> {linha}")
                p = linha.split()
                if p[0] == "espera":
                    time.sleep(float(p[1]) / 1000.0)
                elif not executa(linha, mus):
                    break
        else:
            for linha in sys.stdin:
                try:
                    if not executa(linha, mus):
                        break
                except (IndexError, ValueError) as e:
                    log(f"comando incompleto ou invalido: {e}")
    except KeyboardInterrupt:
        pass
    parar.set()
    time.sleep(0.05)
    listar(mus)


if __name__ == "__main__":
    main()
