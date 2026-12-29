"""Texts people read, kept in one place for the parts of the SDK that share them."""

CONNECTOME_LOAD_MESSAGE = (
    "FEAGI can't load a connectome yet. Start with a genome instead, for example: "
    "feagi start --genome ./my_brain.genome"
)

CONNECTOME_SAVE_MESSAGE = (
    "FEAGI can't save a connectome yet. You can save the genome, but it doesn't keep what the brain has learned: "
    "feagi download genome --output my_brain.genome --timeout 30"
)

CONNECTOME_CHECK_MESSAGE = (
    "FEAGI can't check or update a connectome yet. Start with a genome instead, "
    "for example: feagi start --genome ./my_brain.genome"
)
