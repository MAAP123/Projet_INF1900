/*
 * Noms: Arij Aboutajeddine, Jean Paul Ardo, Mouhammad Al Amine Pouye, Fatima Chourifi
 * Section: 03
 * Équipe: 5355
 * Fichier: fsm.hpp
 *
 * Description: Template pour la gestion de machines à états finis.
 * Permet d'exécuter une étape de la machine en déléguant l'action à une fonction ou un objet.
 *
 * Identifications matérielles:
 * - Aucune (Logique pure)
 */

#pragma once

namespace fsm
{
  template <typename State>
  inline void step(State &s, void (*dispatch)(State &)) { dispatch(s); }
}
