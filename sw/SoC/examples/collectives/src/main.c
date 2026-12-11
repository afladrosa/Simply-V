#include "simplyv.h"
#include "rdma.h"
#include "coll.h"
#include <stdint.h>


#define EXCHANGE_SIZE 16u  // words of the message exchanged between the two ranks

// CMAC Base Address
#define CMAC_BASEADDR   ((uintptr_t)_peripheral_CMAC_CSR_start)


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





// Test dello scambio: ogni rank manda il suo vettore (RANK * 100 + i) e riceve quello dell'altro
static int test_exchange(void)
{
    uint32_t tx_data[EXCHANGE_SIZE];
    uint32_t rx_data[EXCHANGE_SIZE] = {0};

    for (uint32_t i = 0; i < EXCHANGE_SIZE; i++) {
        tx_data[i] = RANK * 100 + i;
    }
    if (coll_send(tx_data, EXCHANGE_SIZE * sizeof(uint32_t), 0) != SIMPLYV_OK) {
        return SIMPLYV_ERROR;
    }
    if (coll_wait(EXCHANGE_SIZE * sizeof(uint32_t)) != SIMPLYV_OK) {
        return SIMPLYV_ERROR;
    }
    coll_read(rx_data, EXCHANGE_SIZE * sizeof(uint32_t), 0);

    // Controllo: l'altro rank ha mandato (1 - RANK) * 100 + i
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
        return SIMPLYV_ERROR;
    }
    printf("Exchange OK\n\r");
    return SIMPLYV_OK;
}

// Test del broadcast: il rank 0 (root) manda 1000 + i, alla fine entrambi i rank devono avere 1000 + i
static int test_bcast(void)
{
    const uint32_t root = 0;
    uint32_t buf[EXCHANGE_SIZE];

    // Il root prepara i dati, l'altro rank parte da zeri
    for (uint32_t i = 0; i < EXCHANGE_SIZE; i++) {
        buf[i] = (RANK == root) ? 1000 + i : 0;
    }

    if (coll_bcast(buf, EXCHANGE_SIZE, root) != SIMPLYV_OK) {
        return SIMPLYV_ERROR;
    }

    // Controllo su entrambi i rank: sul root buf non è cambiato, sull'altro è arrivato il vettore del root
    uint32_t errors = 0;
    for (uint32_t i = 0; i < EXCHANGE_SIZE; i++) {
        uint32_t expected = 1000 + i;
        if (buf[i] != expected) {
            printf("  word %lu: got %lu, expected %lu\n\r", (unsigned long)i,
                   (unsigned long)buf[i], (unsigned long)expected);
            errors++;
        }
    }
    if (errors != 0u) {
        printf("Broadcast ERROR: %lu wrong words\n\r", (unsigned long)errors);
        return SIMPLYV_ERROR;
    }
    printf("Broadcast OK (root %lu)\n\r", (unsigned long)root);
    return SIMPLYV_OK;
}


// Test della reduce: il rank 0 ha i, il rank 1 ha 1000 + i; il root (rank 0) deve ottenere 1000 + 2*i
static int test_reduce(void)
{
    const uint32_t root = 0;
    uint32_t sendbuf[EXCHANGE_SIZE];
    uint32_t recvbuf[EXCHANGE_SIZE] = {0};

    // Ogni rank prepara il suo vettore
    for (uint32_t i = 0; i < EXCHANGE_SIZE; i++) {
        sendbuf[i] = (RANK == 0) ? i : 1000 + i;
    }

    if (coll_reduce(sendbuf, recvbuf, EXCHANGE_SIZE, root) != SIMPLYV_OK) {
        return SIMPLYV_ERROR;
    }

    // Controllo solo sul root: la somma elemento per elemento è i + (1000 + i) = 1000 + 2*i
    if (RANK == root) {
        uint32_t errors = 0;
        for (uint32_t i = 0; i < EXCHANGE_SIZE; i++) {
            uint32_t expected = 1000 + 2 * i;
            if (recvbuf[i] != expected) {
                printf("  word %lu: got %lu, expected %lu\n\r", (unsigned long)i,
                       (unsigned long)recvbuf[i], (unsigned long)expected);
                errors++;
            }
        }
        if (errors != 0u) {
            printf("Reduce ERROR: %lu wrong words\n\r", (unsigned long)errors);
            return SIMPLYV_ERROR;
        }
    }
    printf("Reduce OK (root %lu)\n\r", (unsigned long)root);
    return SIMPLYV_OK;
}


static int test_allreduce(void)
{
    uint32_t sendbuf[EXCHANGE_SIZE];
    uint32_t recvbuf[EXCHANGE_SIZE] = {0};

    // Ogni rank prepara il suo vettore
    for (uint32_t i = 0; i < EXCHANGE_SIZE; i++) {
        sendbuf[i] = (RANK == 0) ? i : 1000 + i;
    }

    if (coll_allreduce(sendbuf, recvbuf, EXCHANGE_SIZE) != SIMPLYV_OK) {
        return SIMPLYV_ERROR;
    }

    // Controllo su entrambi i rank: la somma elemento per elemento è i + (1000 + i) = 1000 + 2*i
    uint32_t errors = 0;
    for (uint32_t i = 0; i < EXCHANGE_SIZE; i++) {
        uint32_t expected = 1000 + 2 * i;
        if (recvbuf[i] != expected) {
            printf("  word %lu: got %lu, expected %lu\n\r", (unsigned long)i,
                   (unsigned long)recvbuf[i], (unsigned long)expected);
            errors++;
        }
    }
    if (errors != 0u) {
        printf("All-Reduce ERROR: %lu wrong words\n\r", (unsigned long)errors);
        return SIMPLYV_ERROR;
    }
    printf("All-Reduce OK\n\r");
    return SIMPLYV_OK;
}


// Test dell'allgather: il rank 0 ha i, il rank 1 ha 1000 + i; alla fine entrambi devono avere
// [0, 1, ..., EXCHANGE_SIZE-1, 1000, 1001, ..., 1000+EXCHANGE_SIZE-1]
static int test_allgather(void)
{
    uint32_t sendbuf[EXCHANGE_SIZE];
    uint32_t recvbuf[2 * EXCHANGE_SIZE] = {0};

    // Ogni rank prepara il suo pezzo
    for (uint32_t i = 0; i < EXCHANGE_SIZE; i++) {
        sendbuf[i] = (RANK == 0) ? i : 1000 + i;
    }

    if (coll_allgather(sendbuf, recvbuf, EXCHANGE_SIZE) != SIMPLYV_OK) {
        return SIMPLYV_ERROR;
    }

    // Controllo su entrambi i rank: prima il pezzo del rank 0 (i), poi quello del rank 1 (1000 + i)
    uint32_t errors = 0;
    for (uint32_t i = 0; i < 2 * EXCHANGE_SIZE; i++) {
        uint32_t expected = (i < EXCHANGE_SIZE) ? i : 1000 + (i - EXCHANGE_SIZE);
        if (recvbuf[i] != expected) {
            printf("  word %lu: got %lu, expected %lu\n\r", (unsigned long)i,
                   (unsigned long)recvbuf[i], (unsigned long)expected);
            errors++;
        }
    }
    if (errors != 0u) {
        printf("Allgather ERROR: %lu wrong words\n\r", (unsigned long)errors);
        return SIMPLYV_ERROR;
    }
    printf("Allgather OK\n\r");
    return SIMPLYV_OK;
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

    
    // Test dello scambio di messaggi tra i due rank
    /*if (test_exchange() != SIMPLYV_OK) {
        return 1;
    } 
        */
        

    // Test del broadcast: il rank 0 manda un vettore, l'altro lo riceve
    if (test_bcast() != SIMPLYV_OK) {
        return 1;
    } 
    


    /*if (test_reduce() != SIMPLYV_OK) {
        return 1;
    }*/

   /* if (test_allreduce() != SIMPLYV_OK) {
        return 1;
    }

    */
    /*
    if (test_allgather() != SIMPLYV_OK) {
        return 1;
    }
    */

    

    return 0;

}