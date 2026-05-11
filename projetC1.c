#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <float.h>
#include <time.h>

typedef struct Drone {
    int id;
    float x;
    float y;
    float z;
} Drone;
typedef struct {
    const Drone *a;
    const Drone *b;
    float distance2;
} ClosestPair;
static float squared_distance(const Drone *p, const Drone *q) {
    float dx = p->x - q->x;
    float dy = p->y - q->y;
    float dz = p->z - q->z;
    return dx*dx + dy*dy + dz*dz;
}
static void init_closest_pair(ClosestPair *cp) {
    cp->a = NULL;
    cp->b = NULL;
    cp->distance2 = FLT_MAX;
}
static void try_update(ClosestPair *cp, const Drone *p, const Drone *q) {
    float d2 = squared_distance(p, q);
    if (d2 < cp->distance2) {
        cp->distance2 = d2;
        cp->a = p;
        cp->b = q;
    }
}

static int compare_by_x(const void *pa, const void *pb) {
    const Drone *a = *(const Drone * const *)pa;
    const Drone *b = *(const Drone * const *)pb;
    
    if (a->x < b->x) return -1;
    if (a->x > b->x) return 1;
    if (a->y < b->y) return -1;
    if (a->y > b->y) return 1;
    if (a->z < b->z) return -1;
    if (a->z > b->z) return 1;
    if (a->id < b->id) return -1;
    if (a->id > b->id) return 1;
    return 0;
}
static int compare_by_y(const void *pa, const void *pb) {
    const Drone *a = *(const Drone * const *)pa;
    const Drone *b = *(const Drone * const *)pb;
    
    if (a->y < b->y) return -1;
    if (a->y > b->y) return 1;
    if (a->x < b->x) return -1;
    if (a->x > b->x) return 1;
    if (a->z < b->z) return -1;
    if (a->z > b->z) return 1;
    if (a->id < b->id) return -1;
    if (a->id > b->id) return 1;
    return 0;
}

static ClosestPair brute_force_3d(Drone * const *points, size_t count) {
    ClosestPair result;
    init_closest_pair(&result);
    for (Drone * const *i = points; i < points + count; ++i) {
        /* Boucle interne : j commence après i */
        for (Drone * const *j = i + 1; j < points + count; ++j) {
            try_update(&result, *i, *j);
        }
    }
    
    return result;
}
static void check_strip(Drone * const *strip, size_t strip_size, 
                        ClosestPair *best, float min_distance) {
    
    for (Drone * const *i = strip; i < strip + strip_size; ++i) {
        const Drone *pi = *i;
        
        
        for (Drone * const *j = i + 1; j < strip + strip_size; ++j) {
            const Drone *pj = *j;
            
            
            float dy = pj->y - pi->y;
            
            
            if (dy >= min_distance) break;
            
            float dx = pj->x - pi->x;
            if (fabsf(dx) >= min_distance) continue;
            
            float dz = pj->z - pi->z;
            if (fabsf(dz) >= min_distance) continue;
            
            
            float d2 = dx*dx + dy*dy + dz*dz;
            if (d2 < best->distance2) {
                best->distance2 = d2;
                best->a = pi;
                best->b = pj;
                min_distance = sqrtf(d2);  /* Réduction dynamique */
            }
        }
    }
}
static ClosestPair divide_and_conquer(Drone * const *px, Drone * const *py,
                                      size_t n, Drone **buffer,
                                      unsigned char *id_flag) {
   
    if (n <= 16) {
        return brute_force_3d(px, n);
    }
    
    size_t mid_index = n / 2;
    Drone * const *left_px = px;
    Drone * const *right_px = px + mid_index;
    size_t left_count = mid_index;
    size_t right_count = n - mid_index;
    const Drone *mid_point = *right_px;
    float mid_x = mid_point->x;
    
    
    for (Drone * const *it = left_px; it < left_px + left_count; ++it) {
        const Drone *p = *it;
        *(id_flag + p->id) = 1;
    }
    
   
    Drone **left_py = buffer;
    Drone **right_py = buffer + left_count;
    Drone **left_writer = left_py;
    Drone **right_writer = right_py;
    
    for (Drone * const *it = py; it < py + n; ++it) {
        Drone *p = *it;
        if (*(id_flag + p->id)) {
            *left_writer = p;
            ++left_writer;
        } else {
            *right_writer = p;
            ++right_writer;
        }
    }
    
    
    for (Drone * const *it = left_px; it < left_px + left_count; ++it) {
        const Drone *p = *it;
        *(id_flag + p->id) = 0;
    }
    
   
    ClosestPair left_result = divide_and_conquer(left_px, left_py, left_count,
                                                  buffer + n, id_flag);
    ClosestPair right_result = divide_and_conquer(right_px, right_py, right_count,
                                                   buffer + n, id_flag);
    
    
    ClosestPair best = (left_result.distance2 <= right_result.distance2) 
                       ? left_result : right_result;
    float current_min_dist = sqrtf(best.distance2);
    
    
    Drone **strip = buffer;
    size_t strip_size = 0;
    
    for (Drone * const *it = py; it < py + n; ++it) {
        Drone *p = *it;
        float dx_to_mid = p->x - mid_x;
        if (fabsf(dx_to_mid) < current_min_dist) {
            *(strip + strip_size) = p;
            ++strip_size;
        }
    }
    
    
    if (strip_size > 1) {
        check_strip(strip, strip_size, &best, current_min_dist);
    }
    return best;
}
ClosestPair find_closest_drones(Drone *swarm, size_t drone_count) {
    
    if (swarm == NULL || drone_count < 2) {
        ClosestPair empty;
        init_closest_pair(&empty);
        return empty;
    }
    
    
    Drone **sorted_by_x = (Drone **)malloc(drone_count * sizeof(Drone *));
    Drone **sorted_by_y = (Drone **)malloc(drone_count * sizeof(Drone *));
    
    if (sorted_by_x == NULL || sorted_by_y == NULL) {
        fprintf(stderr, "Erreur : allocation mémoire impossible\n");
        exit(EXIT_FAILURE);
    }
    
    
    for (size_t offset = 0; offset < drone_count; ++offset) {
        
        Drone *current = (Drone *)((char *)swarm + offset * sizeof(Drone));
        *(sorted_by_x + offset) = current;
        *(sorted_by_y + offset) = current;
    }
    
    
    qsort(sorted_by_x, drone_count, sizeof(Drone *), compare_by_x);
    qsort(sorted_by_y, drone_count, sizeof(Drone *), compare_by_y);
    
    
    Drone **temp_buffer = (Drone **)malloc(2 * drone_count * sizeof(Drone *));
    
    unsigned char *id_markers = (unsigned char *)calloc(drone_count, sizeof(unsigned char));
    
    if (temp_buffer == NULL || id_markers == NULL) {
        fprintf(stderr, "Erreur : allocation mémoire impossible\n");
        exit(EXIT_FAILURE);
    }
    
    ClosestPair result = divide_and_conquer(sorted_by_x, sorted_by_y,
                                             drone_count, temp_buffer,
                                             id_markers);
    
    
    free(sorted_by_x);
    free(sorted_by_y);
    free(temp_buffer);
    free(id_markers);
    
    return result;
}
static void generate_swarm(Drone *swarm, size_t count) {
    for (size_t idx = 0; idx < count; ++idx) {
        Drone *d = (Drone *)((char *)swarm + idx * sizeof(Drone));
        d->id = (int)idx;
        d->x = (float)(rand() % 20000 - 10000) / 100.0f;
        d->y = (float)(rand() % 20000 - 10000) / 100.0f;
        d->z = (float)(rand() % 20000 - 10000) / 100.0f;
    }
}
static void print_drone(const Drone *d, const char *label) {
    printf("  %s : Drone #%d | coordonnées (%.2f, %.2f, %.2f)\n",
           label, d->id, d->x, d->y, d->z);
}
int main(int argc, char *argv[]) {
    const size_t SWARM_SIZE = 10000;  
    printf(" Allocation de l'entrepôt mémoire...\n");
    Drone *swarm = (Drone *)malloc(SWARM_SIZE * sizeof(Drone));
    
    if (swarm == NULL) {
        fprintf(stderr, "ERREUR FATALE : Impossible d'allouer %zu drones\n", SWARM_SIZE);
        return EXIT_FAILURE;
    }
    printf("   Entrepôt unique de %zu octets alloué\n", SWARM_SIZE * sizeof(Drone));
    printf("   Adresse de base : %p\n", (void *)swarm);
    printf("Génération de l'essaim de %zu drones...\n", SWARM_SIZE);
    srand((unsigned int)time(NULL));
    generate_swarm(swarm, SWARM_SIZE);
    printf("   Essaim généré avec succès\n");
    
    printf(" Recherche de la paire la plus proche (algorithme O(n log n))...\n");
    
    clock_t start_time = clock();
    ClosestPair result = find_closest_drones(swarm, SWARM_SIZE);
    clock_t end_time = clock();
    double elapsed = (double)(end_time - start_time) / CLOCKS_PER_SEC;
    printf("    ✓ Recherche terminée en %.3f secondes\n\n", elapsed);
    if (result.a != NULL && result.b != NULL) {
        float real_distance = sqrtf(result.distance2);
        print_drone(result.a, "Drone A");
        print_drone(result.b, "Drone B");
        printf("\n  Distance au carré : %.6f\n", result.distance2);
        printf(" Distance euclidienne : %.6f\n", real_distance);
    } else {
        printf(" Aucune paire valide trouvée\n");
    }
    return EXIT_SUCCESS;
}