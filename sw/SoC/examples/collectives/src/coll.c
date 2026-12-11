// Libreria di collective per due nodi (vedi inc/coll.h): funzioni base (coll_send, coll_wait, coll_read)
// e collective (broadcast, reduce, allreduce, allgather).

#include "coll.h"
#include <stdint.h>

#if !defined(RANK) || ((RANK != 0) && (RANK != 1))
#error "Compila con make RANK=0 oppure make RANK=1"
#endif

// Offset in the local TX buffer where every message is put before being sent (multiple of 64)
#define TXBUF_OFFSET          0x0u

// Polling loops of coll_wait before giving up
#define WAIT_TIMEOUT          100000000u

// Responder fence register (not in rdma.h): write any value to arm it, then poll bit 0 until it is 1
#define RDMA_RESP_FENCE_REG   (RDMA_RESP_BASE + 0x02C)


// FUNZIONI BASE

// Manda bytes byte (multiplo di 4) da data al peer, nella posizione remote_off (multiplo di 64) del suo buffer RX.
// Usa sempre TXBUF_OFFSET nel buffer TX locale: ritorna dopo che l'engine ha letto il messaggio, quindi il buffer è di nuovo libero.
// Restituisce SIMPLYV_OK, oppure SIMPLYV_ERROR se il post fallisce o l'engine resta occupato.
int coll_send(const uint32_t* data, uint32_t bytes, uint32_t remote_off){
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
int coll_wait(uint32_t bytes){
    static uint32_t checked_bytes =0; // byte dei messaggi già arrivati e già segnalati da coll_wait nelle chiamate precedenti
                                      // static perché il valore deve essere mantenuto tra le chiamate successive di coll_wait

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


// Copia bytes byte (multiplo di 4) dal buffer RX locale, a partire da rx_off, nell'array data.
// Da chiamare dopo coll_wait, quando il messaggio è già nel buffer RX.
void coll_read(uint32_t* data, uint32_t bytes, uint32_t rx_off){
    // Ciclo che legge i dati dal buffer RX locale, a partire da rx_off, 4 byte alla volta (il buffer è word-aligned)
    for(uint32_t i=0; i<bytes/4; i++){
        data[i] = rdma_rxbuf_read(RDMA_BASEADDR, rx_off + i*4);
    }
}


// COLLECTIVE

// Broadcast
int coll_bcast(uint32_t* buf, uint32_t count, uint32_t root){
    if(RANK == root){
        // Il root manda il vettore all'altro rank
        if(coll_send(buf, count * sizeof(uint32_t), 0) != SIMPLYV_OK){
            return SIMPLYV_ERROR;
        }
    } else {
        // L'altro rank aspetta il messaggio dal root e lo copia in buf
        if(coll_wait(count * sizeof(uint32_t)) != SIMPLYV_OK){
            return SIMPLYV_ERROR;
        }
        coll_read(buf, count * sizeof(uint32_t), 0);
    }
    return SIMPLYV_OK;
}


// Reduce
int coll_reduce(const uint32_t* sendbuf, uint32_t* recvbuf, uint32_t count, uint32_t root){
    if(RANK == root){
        // Il root aspetta il vettore dell'altro rank e lo somma al suo, leggendolo direttamente
        // dal buffer RX (senza copia in un array temporaneo)
        if(coll_wait(count * sizeof(uint32_t)) != SIMPLYV_OK){
            return SIMPLYV_ERROR;
        }
        for (uint32_t i = 0; i < count; i++) {
            recvbuf[i] = sendbuf[i] + rdma_rxbuf_read(RDMA_BASEADDR, i * 4);
        }
    } else {
        // L'altro rank manda il suo vettore al root
        if(coll_send(sendbuf, count * sizeof(uint32_t), 0) != SIMPLYV_OK){
            return SIMPLYV_ERROR;
        }
    }
    return SIMPLYV_OK;
}


// Allreduce (somma): ogni rank manda il suo vettore all'altro e somma quello che riceve al suo.
// Con due rank basta uno scambio: alla fine entrambi hanno la somma elemento per elemento.
int coll_allreduce(const uint32_t* sendbuf, uint32_t* recvbuf, uint32_t count){
    // Manda il proprio vettore all'altro rank
    if (coll_send(sendbuf, count * sizeof(uint32_t), 0) != SIMPLYV_OK) {
        return SIMPLYV_ERROR;
    }
    // Aspetta il vettore dell'altro rank
    if (coll_wait(count * sizeof(uint32_t)) != SIMPLYV_OK) {
        return SIMPLYV_ERROR;
    }
    // Somma: il proprio elemento più quello dell'altro, letto direttamente dal buffer RX
    for (uint32_t i = 0; i < count; i++) {
        recvbuf[i] = sendbuf[i] + rdma_rxbuf_read(RDMA_BASEADDR, i * 4);
    }
    return SIMPLYV_OK;
}


// Allgather: ogni rank ha un pezzo di count interi; alla fine entrambi hanno i due pezzi in fila, in ordine di rank
// (recvbuf lungo 2 * count: pezzo del rank 0, poi pezzo del rank 1)
int coll_allgather(const uint32_t* sendbuf, uint32_t* recvbuf, uint32_t count){
    const uint32_t peer_rank = 1 - RANK;

    // Il proprio pezzo va direttamente nella propria posizione di recvbuf (senza rete)
    for (uint32_t i = 0; i < count; i++) {
        recvbuf[RANK * count + i] = sendbuf[i];
    }
    // Manda il proprio pezzo all'altro rank
    if (coll_send(sendbuf, count * sizeof(uint32_t), 0) != SIMPLYV_OK) {
        return SIMPLYV_ERROR;
    }
    // Aspetta il pezzo dell'altro rank e lo copia nella sua posizione di recvbuf
    if (coll_wait(count * sizeof(uint32_t)) != SIMPLYV_OK) {
        return SIMPLYV_ERROR;
    }
    coll_read(&recvbuf[peer_rank * count], count * sizeof(uint32_t), 0);
    return SIMPLYV_OK;
}