#include "simplyv.h"
#include "rdma.h"
#include <stdint.h>


#define EXCHANGE_SIZE 16u  // words of the message exchanged between the two ranks

// CMAC Base Address
#define CMAC_BASEADDR   ((uintptr_t)_peripheral_CMAC_CSR_start)
// RDMA register offsets in rdma.h already include +0x10000.
#define RDMA_BASEADDR   ((uintptr_t)_peripheral_CMAC_CSR_start)


#define RANK0_MAC     { 0x00, 0x0A, 0x35, 0xDE, 0xAD, 0x01 }
#define RANK0_IP      RDMA_IPV4(22, 1, 212, 10)

#define RANK1_MAC     { 0x00, 0x0A, 0x35, 0xDE, 0xAD, 0x02 }
#define RANK1_IP      RDMA_IPV4(22, 1, 212, 11)

// Busy wait (approximate, main clock at 100 MHz)
#define LOOPS_PER_MS        10000u
#define LINK_PRINT_MS       2000u

// RDMA responder configuration
#define RX_MR_INDEX         0u
#define RX_MR_KEY           0x5Au
#define RX_PD               1u


#define PEER_R_KEY   RDMA_R_KEY(RX_MR_INDEX, RX_MR_KEY)
#define PEER_ADDR    0x0u

// QP used by both ranks, to send and to receive (first QPN after the engine reset)
#define COLL_QPN   RDMA_FIRST_QPN

// Offset in the local TX buffer where every message is put before being sent (multiple of 64)
#define TXBUF_OFFSET   0x0u


#define WAIT_TIMEOUT 100000000u  

// RDMA responder registers (offsets from RDMA_BASEADDR)
#define RDMA_RESP_FENCE_REG   (RDMA_RESP_BASE + 0x02C)


static void delay_ms(uint32_t ms)
{
  for (volatile uint32_t i = 0; i < ms * LOOPS_PER_MS; i++);
}

static void print_ip(uint32_t ip)
{
  printf("%u.%u.%u.%u", (unsigned)(ip >> 24), (unsigned)((ip >> 16) & 0xFF), (unsigned)((ip >> 8) & 0xFF), (unsigned)(ip & 0xFF));
}

static void print_qp(const rdma_qp_info_t* qp)
{
  printf("  QP %lu: state %lu, syndrome 0x%02lx, remote QPN 0x%lx, remote IP ", (unsigned long)qp->loc_qpn,
         (unsigned long)qp->state, (unsigned long)qp->syndrome, (unsigned long)qp->rem_qpn);
  print_ip(qp->rem_ip);
  printf(", local PSN %lu, remote PSN %lu, acked PSN %lu\n\r", (unsigned long)qp->loc_psn,
         (unsigned long)qp->rem_psn, (unsigned long)qp->rem_acked_psn);
}

// Initialize the CMAC and wait for the link (RX aligned)
// NOTE: the link comes up only once the peer CMAC is initialized too (TX enabled, same RS-FEC setting),
//       so wait without timeout: the board started first waits here for the other board to start too.
static void cmac_link_up()
{
  printf("Initializing the CMAC...\n\r");
  xlnx_cmac_init(CMAC_BASEADDR);

  uint32_t status = xlnx_cmac_rx_status(CMAC_BASEADDR);
  for (uint32_t ms = 0; (status & CMAC_STAT_RX_STATUS) == 0u; ms += 10) {
    if ((ms % LINK_PRINT_MS) == 0u) {
      printf("Waiting for the link, i.e. for the peer CMAC (STAT_RX_STATUS 0x%08lx)...\n\r", (unsigned long)status);
    }
    delay_ms(10);
    status = xlnx_cmac_rx_status(CMAC_BASEADDR);
  }
  printf("CMAC link up (STAT_RX_STATUS 0x%08lx)\n\r", (unsigned long)status);
}


// Lato requester dell'engine RDMA: apre il QP usato per mandare all'altra scheda. Una richiesta CM "apri QP" (QP COLL_QPN dell'altra
// scheda, R_Key della sua MR, indirizzo base PEER_ADDR) viene costruita come se arrivasse dall'altra scheda e
// iniettata nel motore locale, che apre il primo QP libero (COLL_QPN dopo il reset) e lo porta in RTS. Poi il QP
// viene controllato e collegato al buffer TX (rdma_post_write). Qui non viene mandato nessun dato.
// Restituisce SIMPLYV_OK, oppure SIMPLYV_ERROR se il QP non si apre o non è COLL_QPN.
static int qp_open(const rdma_node_t* local, const rdma_node_t* peer)
{
  uint8_t frame[RDMA_CM_FRAME_BYTES];
  size_t frame_size;
  rdma_cm_req_t req = { 0 };
  rdma_qp_info_t qp;

 
  uint32_t qpn = 0;

  req.peer_qpn   = COLL_QPN;
  req.peer_r_key = PEER_R_KEY;
  req.peer_addr  = PEER_ADDR;



  // Open a QP (the engine moves it to RTS)
  printf("Opening a QP...\n\r");
  req.req_type = RDMA_CM_REQ_OPEN_QP;
  req.qpn      = 0;
  frame_size = rdma_cm_frame(frame, local, peer, &req);
  if (rdma_inject(RDMA_BASEADDR, frame, frame_size) != SIMPLYV_OK) {
    printf("ERROR: injection failed\n\r");
    return SIMPLYV_ERROR;
  }
  delay_ms(1);

  // Look for the QP in RTS
  for (uint32_t i = 0; i < RDMA_N_QUEUE_PAIRS; i++) {
    if ((rdma_qp_spy(RDMA_BASEADDR, RDMA_FIRST_QPN + i, &qp) == SIMPLYV_OK) && (qp.state == RDMA_QP_STATE_RTS) &&
        (qp.rem_qpn == COLL_QPN) && (qp.rem_ip == peer->ip)) {
      qpn = RDMA_FIRST_QPN + i;
      print_qp(&qp);
      break;
    }
  }
  if (qpn == 0) {
    printf("ERROR: no QP in RTS\n\r");
    return SIMPLYV_ERROR;
  }

    // The QP opened must be COLL_QPN: the peer writes to our responder on that QPN
  if (qpn != COLL_QPN) {
    printf("ERROR: QP %lu opened, expected %lu\n\r", (unsigned long)qpn, (unsigned long)COLL_QPN);
    return SIMPLYV_ERROR;
  }

  rdma_tx_source(RDMA_BASEADDR, qpn, RDMA_TX_SRC_PORTS);

  return SIMPLYV_OK;

}


// Lato responder del motore RDMA: prepara la scheda a ricevere le scritture dell'altra. Svuota il buffer RX,
// registra una memory region (RX_MR_INDEX, chiave RX_MR_KEY, PD RX_PD, scrittura remota) su tutto il buffer RX
// e configura il QP del responder COLL_QPN per accettare scritture solo dal QP COLL_QPN all'IP dell'altra scheda,
// a partire dal PSN 0. Poi accende il responder. Qui non si riceve nessun dato: l'altra scheda scriverà dopo nel buffer RX.
// Restituisce SIMPLYV_OK, oppure SIMPLYV_ERROR se lo svuotamento del buffer RX o la configurazione del responder fallisce.
static int resp_setup(const rdma_node_t* peer)
{
  uint32_t rxbuf_bytes = ioread32(RDMA_BASEADDR + RDMA_RXBUF_SIZE_REG);
  rdma_mr_t mr = { .index = RX_MR_INDEX, .key = RX_MR_KEY, .pd = RX_PD, .perms = RDMA_MR_REMOTE_WRITE,
                   .base = 0, .length = rxbuf_bytes };
// QP del responder: riceve sul nostro QP COLL_QPN e accetta scritture solo dal QP COLL_QPN dell'altra scheda
// (il suo requester, primo QP aperto dopo il reset dell'engine) e solo dal suo IP; primo PSN atteso 0, stesso PD della MR
  rdma_resp_qp_t qp = { .qpn = COLL_QPN, .rem_qpn = COLL_QPN, .rem_ip = peer->ip, .start_psn = 0, .pd = RX_PD };

  if (rdma_rxbuf_clear(RDMA_BASEADDR) != SIMPLYV_OK) {
    printf("ERROR: RX buffer clear\n\r");
    return SIMPLYV_ERROR;
  }
  if ((rdma_resp_mr(RDMA_BASEADDR, &mr) != SIMPLYV_OK) || (rdma_resp_qp(RDMA_BASEADDR, &qp) != SIMPLYV_OK)) {
    printf("ERROR: responder setup\n\r");
    return SIMPLYV_ERROR;
  }
  rdma_resp_enable(RDMA_BASEADDR, 1);

  printf("Responder: MR %lu (R_Key 0x%08lx) over the RX buffer (%lu bytes), QP %lu <- QP %lu of ",
         (unsigned long)mr.index, (unsigned long)RDMA_R_KEY(mr.index, mr.key), (unsigned long)rxbuf_bytes,
         (unsigned long)qp.qpn, (unsigned long)qp.rem_qpn);
  print_ip(qp.rem_ip);
  printf("\n\r");
  return SIMPLYV_OK;
}



static int coll_send(const uint32_t* data, uint32_t bytes, uint32_t remote_off){
    // Ciclo che scrive i dati nel buffer TX locale, a partire da TXBUF_OFFSET, 4 byte alla volta (il buffer è word-aligned)
    for(uint32_t i=0; i<bytes/4; i++){
        rdma_txbuf_write(RDMA_BASEADDR, TXBUF_OFFSET + i*4, data[i]);
    }

    // Invia i dati al peer con un RDMA WRITE, che scrive nel buffer RX del peer a partire da remote_off
    if(rdma_post_write(RDMA_BASEADDR, COLL_QPN, TXBUF_OFFSET, bytes, remote_off) != SIMPLYV_OK){
        printf("ERROR: RDMA WRITE failed\n\r");
        return SIMPLYV_ERROR;
    }   

    // Aspetta che l'engine abbia letto il messaggio dal buffer TX, così il buffer si può riusare
    // (non vuol dire che il peer l'abbia già ricevuto)
    if (rdma_tx_wait_idle(RDMA_BASEADDR) != SIMPLYV_OK) {
        printf("ERROR: TX data source still busy\n\r");
        return SIMPLYV_ERROR;
    }

    return SIMPLYV_OK;
}


// Aspetta che il peer abbia scritto un messaggio di bytes byte nel buffer RX locale.
// Non legge i dati: quando ritorna SIMPLYV_OK il messaggio è già nel buffer RX e si può leggere.
// Restituisce SIMPLYV_ERROR se il messaggio non arriva o la scrittura in memoria non finisce entro il timeout.
static int coll_wait(uint32_t bytes){
    static uint32_t checked_bytes =0; // byte dei messaggi già arrivati e già segnalati da coll_wait nelle chiamate precedenti
                                  //static perché il valore deve essere mantenuto tra le chiamate successive di coll_wait

    uint32_t write_bytes =ioread32(RDMA_BASEADDR + RDMA_RESP_CNT_WRITE_BYTES_REG); // byte accettati dal responder dal reset dell'engine (contatore cumulativo)
    
    uint32_t timeout = WAIT_TIMEOUT;

    // Primo ciclo: aspetta che arrivino bytes byte nuovi rispetto all'ultimo messaggio consumato
    while ((write_bytes-checked_bytes) < bytes) {
        if (--timeout == 0u) {
            printf("ERROR: timeout waiting for %lu bytes\n\r", (unsigned long)bytes);
            return SIMPLYV_ERROR;
        }
        write_bytes = ioread32(RDMA_BASEADDR + RDMA_RESP_CNT_WRITE_BYTES_REG);
    }

    // Fence: il contatore cresce quando il responder accetta il messaggio, ma la scrittura nel buffer RX
    // finisce un attimo dopo. Il fence garantisce che tutte le scritture accettate siano già in memoria.
    iowrite32(RDMA_BASEADDR + RDMA_RESP_FENCE_REG, 1u);           // arm the fence (any value)
    timeout = WAIT_TIMEOUT;
    while ((ioread32(RDMA_BASEADDR + RDMA_RESP_FENCE_REG) & 1u) == 0u) {
        if (--timeout == 0u) {
            printf("ERROR: timeout waiting for the RX buffer writes\n\r");
            return SIMPLYV_ERROR;
        }
    }

    checked_bytes += bytes;   // this message is now consumed: the next call waits for the following one
    return SIMPLYV_OK;
}


static void coll_read(uint32_t* data, uint32_t bytes, uint32_t rx_off){
    // Ciclo che legge i dati dal buffer RX locale, a partire da rx_off, 4 byte alla volta (il buffer è word-aligned)
    for(uint32_t i=0; i<bytes/4; i++){
        data[i] = rdma_rxbuf_read(RDMA_BASEADDR, rx_off + i*4);
    }

}

int main(){

    rdma_node_t rank0 = { .mac = RANK0_MAC, .ip = RANK0_IP };
    rdma_node_t rank1 = { .mac = RANK1_MAC, .ip = RANK1_IP };


    // Entrambi i rank eseguono lo stesso codice e sia mandano sia ricevono:
    // si sceglie una volta sola quale nodo è questa scheda (local) e quale l'altra (peer),
    // poi si usano local e peer ovunque, senza #if per ogni rank.
    const rdma_node_t* local = (RANK == 0) ? &rank0 : &rank1;
    const rdma_node_t* peer  = (RANK == 0) ? &rank1 : &rank0;

    simplyv_init();

    printf("RDMA RoCEv2 collectives, rank %d\n\r", RANK);

    
    // Check the RDMA engine: 
    // Serve a verificare che l'engine RDMA sia presente nel bitstream
    uint32_t id = ioread32(RDMA_BASEADDR + RDMA_ID_REG);
    if (id != RDMA_ID) {
        printf("ERROR: RDMA ID 0x%08lx\n\r", (unsigned long)id);
        return 1;
    }


    // CMAC link
    cmac_link_up();

       
    // Engine reset (no QP open, responder tables empty), then the local addresses of the engine are configured (MAC and IP)
    if (rdma_engine_reset(RDMA_BASEADDR) != SIMPLYV_OK) {
        printf("ERROR: engine reset\n\r");
        return 1;
    }

    // Configura l'engine RDMA con l'indirizzo IP locale e il MAC locale
    rdma_config(RDMA_BASEADDR, local);
    printf("RDMA engine IP ");
    print_ip(local->ip);
    printf("\n\r");


    // Responder: accept the WRITEs of the peer
    if (resp_setup(peer) != SIMPLYV_OK) {
        return 1;
    }

    // Requester: open a QP to send WRITEs to the peer
    if (qp_open(local, peer) != SIMPLYV_OK) {
        return 1;
    }

    printf("Setup OK\n\r");

    // Attende 1 s perché anche il peer abbia acceso il responder prima del primo invio
    // (entrambe le schede mandano e partono quasi insieme). Da sostituire con una barrier.
    delay_ms(1000);

    uint32_t tx_data[EXCHANGE_SIZE];
    for (uint32_t i = 0; i < EXCHANGE_SIZE; i++) {
        tx_data[i] = RANK * 100 + i;
    }
    uint32_t rx_data[EXCHANGE_SIZE] = {0};
    if (coll_send(tx_data, EXCHANGE_SIZE * sizeof(uint32_t), 0) != SIMPLYV_OK) {
      return 1;
    }
    if (coll_wait(EXCHANGE_SIZE * sizeof(uint32_t)) != SIMPLYV_OK) {
        return 1;
    }
    
    coll_read(rx_data, EXCHANGE_SIZE * sizeof(uint32_t), 0); 
    // Check: the peer sent (1 - RANK) * 100 + i
    uint32_t errors = 0;
    for (uint32_t i = 0; i < EXCHANGE_SIZE; i++) {
        uint32_t expected = (1 - RANK) * 100 + i;
        if (rx_data[i] != expected) {
            printf("  word %lu: received %lu, expected %lu\n\r", (unsigned long)i,
                   (unsigned long)rx_data[i], (unsigned long)expected);
            errors++;
        }
    }
    if (errors != 0u) {
        printf("Exchange ERROR: %lu wrong words\n\r", (unsigned long)errors);
        return 1;
    }
    printf("Exchange OK\n\r");

    

    return 0;

}